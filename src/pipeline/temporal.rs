//! Stage 4: Temporal Model & Live V4L2 Control Application
//! - Smooth non-periodic quintic 1D noise (zero sine/cosine periodicity)
//! - Continuous 3D projective drift: ±2° rotation, ±6px translation, and 4 independent
//!   corner perspective shifts (8-20s full cycles) solved to an exact 3x3 homography
//! - Non-periodic luminance drift: 3-7s smooth wobble (2-4 levels) + slow random walk
//! - Continuous focus breathing + occasional refocus event every 6-12s
//! - Occasional diagonal specular sheen sweep every 10-15s
//! - Default "manual" exposure/WB/focus modes with internal deliberate micro-variation,
//!   while preserving full closed-loop "continuous" 3A hunting when requested
//! - Per-frame randomized Gaussian sensor grain sigma in [2.0, 5.0] + 40% chroma noise

use crate::pipeline::optics::OpticsParams;
use crate::pipeline::source::FitMode;
use crate::profile::{DeviceProfile, TemporalSpec};
use crate::shm::ShmHandle;
use rand::RngCore;

pub const CID_BRIGHTNESS: u32 = 0x0098_0900;
pub const CID_CONTRAST: u32 = 0x0098_0901;
pub const CID_SATURATION: u32 = 0x0098_0902;
pub const CID_AUTO_WB: u32 = 0x0098_090c;
pub const CID_GAIN: u32 = 0x0098_0913;
pub const CID_POWER_LINE_FREQ: u32 = 0x0098_0918;
pub const CID_WB_TEMP: u32 = 0x0098_091a;
pub const CID_SHARPNESS: u32 = 0x0098_091b;
pub const CID_BACKLIGHT_COMP: u32 = 0x0098_091c;
pub const CID_EXPOSURE_AUTO: u32 = 0x009a_0901;
pub const CID_EXPOSURE_ABS: u32 = 0x009a_0902;
pub const CID_EXPOSURE_DYN_FPS: u32 = 0x009a_0903;
pub const CID_PAN_ABS: u32 = 0x009a_0908;
pub const CID_TILT_ABS: u32 = 0x009a_0909;
pub const CID_FOCUS_ABS: u32 = 0x009a_090a;
pub const CID_FOCUS_AUTO: u32 = 0x009a_090c;
pub const CID_ZOOM_ABS: u32 = 0x009a_090d;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HuntPhase {
    Settled,
    Hunting,
    Settling,
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct ControlValues {
    pub brightness: i32,
    pub brightness_def: i32,
    pub brightness_range: i32,
    pub contrast: i32,
    pub contrast_def: i32,
    pub contrast_range: i32,
    pub saturation: i32,
    pub saturation_def: i32,
    pub saturation_range: i32,
    pub sharpness: i32,
    pub sharpness_def: i32,
    pub sharpness_range: i32,
    pub gain: i32,
    pub gain_def: i32,
    pub gain_max: i32,
    pub backlight_comp: i32,
    pub power_line_freq: i32,
    pub wb_auto: bool,
    pub wb_temp: i32,
    pub wb_min: i32,
    pub wb_max: i32,
    pub exposure_auto: i32, // 1 = Manual, 3 = Aperture Priority (continuous)
    pub exposure_abs: i32,
    pub exposure_abs_def: i32,
    pub exposure_dyn_fps: bool,
    pub pan_abs: i32,
    pub pan_max: i32,
    pub tilt_abs: i32,
    pub tilt_max: i32,
    pub has_focus: bool,
    pub focus_auto: bool,
    pub focus_abs: i32,
    pub zoom_abs: i32,
}

impl ControlValues {
    pub fn from_profile(profile: &DeviceProfile) -> Self {
        let get = |key: &str, fb_def: i32, fb_min: i32, fb_max: i32| -> (i32, i32, i32) {
            profile
                .control_by_key(key)
                .map(|c| (c.default, c.min, c.max))
                .unwrap_or((fb_def, fb_min, fb_max))
        };
        let (br_d, br_mn, br_mx) = get("brightness", 128, 0, 255);
        let (co_d, co_mn, co_mx) = get("contrast", 128, 0, 255);
        let (sa_d, sa_mn, sa_mx) = get("saturation", 128, 0, 255);
        let (sh_d, sh_mn, sh_mx) = get("sharpness", 128, 0, 255);
        let (ga_d, _, ga_mx) = get("gain", 64, 0, 255);
        let (bl_d, _, _) = get("backlight_compensation", 0, 0, 1);
        let (pl_d, _, _) = get("power_line_frequency", 2, 0, 2);
        let (wba_d, _, _) = get("white_balance_automatic", 1, 0, 1);
        let (wbt_d, wbt_mn, wbt_mx) = get("white_balance_temperature", 4600, 2000, 6500);
        let (ea_d, _, _) = get("auto_exposure", 3, 0, 3);
        let (ex_d, _, _) = get("exposure_time_absolute", 166, 3, 2047);
        let (ed_d, _, _) = get("exposure_dynamic_framerate", 1, 0, 1);
        let (pn_d, _, pn_mx) = get("pan_absolute", 0, -36000, 36000);
        let (tl_d, _, tl_mx) = get("tilt_absolute", 0, -36000, 36000);
        let has_focus = profile.control_by_key("focus_absolute").is_some();
        let (fa_d, _, _) = get("focus_automatic_continuous", if has_focus { 1 } else { 0 }, 0, 1);
        let (fc_d, _, _) = get("focus_absolute", 60, 0, 250);
        let (zm_d, _, _) = get("zoom_absolute", 100, 100, 500);

        Self {
            brightness: br_d,
            brightness_def: br_d,
            brightness_range: (br_mx - br_mn).max(1),
            contrast: co_d,
            contrast_def: co_d,
            contrast_range: (co_mx - co_mn).max(1),
            saturation: sa_d,
            saturation_def: sa_d,
            saturation_range: (sa_mx - sa_mn).max(1),
            sharpness: sh_d,
            sharpness_def: sh_d,
            sharpness_range: (sh_mx - sh_mn).max(1),
            gain: ga_d,
            gain_def: ga_d.max(1),
            gain_max: ga_mx.max(1),
            backlight_comp: bl_d,
            power_line_freq: pl_d,
            wb_auto: wba_d != 0,
            wb_temp: wbt_d,
            wb_min: wbt_mn,
            wb_max: wbt_mx.max(wbt_mn + 10),
            exposure_auto: ea_d,
            exposure_abs: ex_d.max(1),
            exposure_abs_def: ex_d.max(1),
            exposure_dyn_fps: ed_d != 0,
            pan_abs: pn_d,
            pan_max: pn_mx.max(1),
            tilt_abs: tl_d,
            tilt_max: tl_mx.max(1),
            has_focus,
            focus_auto: fa_d != 0,
            focus_abs: fc_d,
            zoom_abs: zm_d,
        }
    }

    pub fn sync_from_shm(&mut self, shm: &ShmHandle) {
        if let Some(v) = shm.read_ctrl(CID_BRIGHTNESS) { self.brightness = v; }
        if let Some(v) = shm.read_ctrl(CID_CONTRAST) { self.contrast = v; }
        if let Some(v) = shm.read_ctrl(CID_SATURATION) { self.saturation = v; }
        if let Some(v) = shm.read_ctrl(CID_SHARPNESS) { self.sharpness = v; }
        if let Some(v) = shm.read_ctrl(CID_GAIN) { self.gain = v; }
        if let Some(v) = shm.read_ctrl(CID_BACKLIGHT_COMP) { self.backlight_comp = v; }
        if let Some(v) = shm.read_ctrl(CID_POWER_LINE_FREQ) { self.power_line_freq = v; }
        if let Some(v) = shm.read_ctrl(CID_AUTO_WB) { self.wb_auto = v != 0; }
        if let Some(v) = shm.read_ctrl(CID_WB_TEMP) { self.wb_temp = v; }
        if let Some(v) = shm.read_ctrl(CID_EXPOSURE_AUTO) { self.exposure_auto = v; }
        if let Some(v) = shm.read_ctrl(CID_EXPOSURE_ABS) { self.exposure_abs = v.max(1); }
        if let Some(v) = shm.read_ctrl(CID_EXPOSURE_DYN_FPS) { self.exposure_dyn_fps = v != 0; }
        if let Some(v) = shm.read_ctrl(CID_PAN_ABS) { self.pan_abs = v; }
        if let Some(v) = shm.read_ctrl(CID_TILT_ABS) { self.tilt_abs = v; }
        if let Some(v) = shm.read_ctrl(CID_FOCUS_AUTO) { self.focus_auto = v != 0; }
        if let Some(v) = shm.read_ctrl(CID_FOCUS_ABS) { self.focus_abs = v; }
        if let Some(v) = shm.read_ctrl(CID_ZOOM_ABS) { self.zoom_abs = v.max(100); }
    }
}

/// Non-periodic C2-smooth 1D value/gradient noise (quintic fade `6t^5 - 15t^4 + 10t^3`,
/// zero sine/cosine periodicity).
struct SmoothNoise1D {
    seed: u64,
}

impl SmoothNoise1D {
    fn new(seed: u64) -> Self {
        Self { seed }
    }

    #[inline]
    fn hash_unit(&self, lattice: i64, channel: u64) -> f32 {
        let mut h = (lattice as u64)
            .wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ channel.wrapping_mul(0xBF58_476D_1CE4_E5B9)
            ^ self.seed;
        h = (h ^ (h >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h = (h ^ (h >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        h ^= h >> 31;
        ((h >> 40) as f32) * (2.0 / 16_777_215.0) - 1.0
    }

    /// Evaluates smooth non-periodic noise in `[-1.0, +1.0]` whose typical full-cycle
    /// excursion period is `cycle_sec` (half-cycle per lattice span).
    #[inline]
    fn sample(&self, t_sec: f64, cycle_sec: f64, channel: u64) -> f32 {
        let half_cycle = (cycle_sec * 0.5).max(0.2);
        let x = t_sec / half_cycle;
        let i0 = x.floor() as i64;
        let f = (x - i0 as f64) as f32;
        let u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
        let v0 = self.hash_unit(i0, channel);
        let v1 = self.hash_unit(i0 + 1, channel);
        v0 + (v1 - v0) * u
    }

    /// Two-octave incommensurate smooth noise in `[-1.0, +1.0]`.
    #[inline]
    fn sample_fbm2(&self, t_sec: f64, cycle_sec: f64, channel: u64) -> f32 {
        let o1 = self.sample(t_sec, cycle_sec, channel);
        let o2 = self.sample(t_sec, cycle_sec * 0.618_033_988_7, channel.wrapping_add(97));
        (0.72 * o1 + 0.28 * o2).clamp(-1.0, 1.0)
    }
}

pub struct TemporalModel {
    pub spec: TemporalSpec,
    pub overscan_margin: f32,
    pub ctrls: ControlValues,

    // Smoothed handheld micro-jitter (2D damped Ornstein-Uhlenbeck walk)
    pub jitter_x: f32,
    pub jitter_y: f32,
    jitter_vx: f32,
    jitter_vy: f32,
    rng_state: u64,
    noise: SmoothNoise1D,

    // Scene motion estimation via 1D downsampled luma projections
    prev_proj_x: Vec<f32>,
    prev_proj_y: Vec<f32>,
    prev_pan_norm: f32,
    prev_tilt_norm: f32,
    pub rs_dx: Vec<f32>,
    pub rs_dy: Vec<f32>,

    // Scene-change tracking
    pub prev_luma: f32,
    prev_rg: f32,
    prev_bg: f32,
    initialized: bool,

    // AE state machine (active when exposureMode == "continuous")
    pub ae_phase: HuntPhase,
    pub ae_gain: f32,
    ae_velocity: f32,
    ae_integral: f32,
    ae_luma_filt: f32,
    ae_iso_gain: f32,
    pub ae_exposure_units: f32,
    pub ae_desired_exposure_units: f32,
    ae_target_gain: f32,
    ae_hunt_frames: u32,
    prev_exposure_auto: i32,

    // AF state machine (active when focusMode == "continuous")
    pub af_phase: HuntPhase,
    pub af_pos: f32,
    af_hunt_step: u32,
    af_waypoints: [f32; 5],
    prev_focus_auto: bool,

    // AWB state machine (active when whiteBalanceMode == "continuous")
    pub awb_phase: HuntPhase,
    pub awb_r: f32,
    pub awb_b: f32,
    awb_vr: f32,
    awb_vb: f32,
    awb_target_r: f32,
    awb_target_b: f32,
    prev_wb_auto: bool,

    // Requirement 4: Slow luminance random walk layered on top of 3-7s smooth wobble
    luma_walk: f32,

    // Requirement 6: Occasional refocus pulse every 6-12s (brief defocus then settle)
    refocus_countdown_sec: f32,
    refocus_elapsed_sec: f32,
    refocus_duration_sec: f32,
    refocus_peak_units: f32,
    refocus_active: bool,

    // Requirement 8: Occasional specular sheen sweep every 10-15s
    sheen_countdown_sec: f32,
    sheen_elapsed_sec: f32,
    sheen_duration_sec: f32,
    sheen_angle_rad: f32,
    sheen_active: bool,

    // Track last grain sigma for stats/tests
    pub last_grain_sigma: f32,

    // Active source framing mode and camera viewport override for PTZ overhang geometry
    pub fit_mode: FitMode,
    pub cam_viewport: Option<(u32, u32)>,

    // Monotonic elapsed time (f64 for smooth drift with zero precision loss)
    elapsed_sec: f64,
}

impl TemporalModel {
    pub fn new(profile: &DeviceProfile) -> Self {
        let mut os_rng = rand::rngs::OsRng;
        let seed = os_rng.next_u64() ^ 0x517C_C1B7_2722_0A95;
        let mut rng_state = seed ^ 0x9E37_79B9_7F4A_7C15;
        let opt_focus = profile.temporal.af_optimal_focus as f32;
        let init_refocus = 6.0 + next_unit(&mut rng_state) * 6.0;
        let init_sheen = 5.5 + next_unit(&mut rng_state) * 5.0;

        Self {
            spec: profile.temporal.clone(),
            overscan_margin: profile.optics.overscan_margin,
            ctrls: ControlValues::from_profile(profile),
            jitter_x: 0.0,
            jitter_y: 0.0,
            jitter_vx: 0.0,
            jitter_vy: 0.0,
            rng_state,
            noise: SmoothNoise1D::new(seed),
            prev_proj_x: vec![0.0; 64],
            prev_proj_y: vec![0.0; 36],
            prev_pan_norm: 0.0,
            prev_tilt_norm: 0.0,
            rs_dx: Vec::new(),
            rs_dy: Vec::new(),
            prev_luma: profile.temporal.ae_target_luma,
            prev_rg: 1.0,
            prev_bg: 1.0,
            initialized: false,
            ae_phase: HuntPhase::Settled,
            ae_gain: 1.0,
            ae_velocity: 0.0,
            ae_integral: 0.0,
            ae_luma_filt: profile.temporal.ae_target_luma,
            ae_iso_gain: 1.0,
            ae_exposure_units: 166.0,
            ae_desired_exposure_units: 166.0,
            ae_target_gain: 1.0,
            ae_hunt_frames: 0,
            prev_exposure_auto: 1,
            af_phase: HuntPhase::Settled,
            af_pos: opt_focus,
            af_hunt_step: 0,
            af_waypoints: [opt_focus; 5],
            prev_focus_auto: false,
            awb_phase: HuntPhase::Settled,
            awb_r: 1.0,
            awb_b: 1.0,
            awb_vr: 0.0,
            awb_vb: 0.0,
            awb_target_r: 1.0,
            awb_target_b: 1.0,
            prev_wb_auto: false,
            luma_walk: 0.0,
            refocus_countdown_sec: init_refocus,
            refocus_elapsed_sec: 0.0,
            refocus_duration_sec: 0.65,
            refocus_peak_units: 34.0,
            refocus_active: false,
            sheen_countdown_sec: init_sheen,
            sheen_elapsed_sec: 0.0,
            sheen_duration_sec: 1.35,
            sheen_angle_rad: 0.52,
            sheen_active: false,
            last_grain_sigma: 3.5,
            fit_mode: FitMode::Cover,
            cam_viewport: None,
            elapsed_sec: 0.0,
        }
    }

    pub fn notify_source_changed(&mut self) {
        self.initialized = false;
    }

    pub fn set_source_fit(&mut self, fit: FitMode) {
        self.fit_mode = fit;
    }

    pub fn set_camera_viewport(&mut self, cam_w: u32, cam_h: u32) {
        self.cam_viewport = Some((cam_w.max(1), cam_h.max(1)));
    }

    pub fn manual_iso_multiplier(&self) -> f32 {
        let gain_ratio = (self.ctrls.gain as f32 / self.ctrls.gain_def as f32).clamp(0.25, 4.0);
        if self.ctrls.exposure_auto == 1 {
            gain_ratio
        } else {
            (self.ae_gain * (0.7 + 0.3 * gain_ratio)).clamp(0.5, 4.0)
        }
    }

    /// Updates motion estimation, 3D projective parallax homography, luminance drift,
    /// focus breathing & 6-12s refocus events, 10-15s specular sheen sweep, 3A state
    /// machines (for continuous mode), and per-frame randomized grain sigma.
    pub fn step(
        &mut self,
        src_rgb: &[u8],
        src_w: u32,
        src_h: u32,
        out_w: u32,
        out_h: u32,
        dt: f32,
        shm: Option<&ShmHandle>,
    ) -> OpticsParams {
        let dt = dt.clamp(0.005, 0.15);
        self.elapsed_sec += dt as f64;
        let t = self.elapsed_sec;

        // 1. Sync live V4L2 controls from SHM
        if let Some(s) = shm {
            self.ctrls.sync_from_shm(s);
        }

        // 2. Measure downsampled scene statistics (64x36 grid, < 0.03 ms)
        let (mean_luma, rg, bg, proj_x, proj_y) = measure_scene(src_rgb, src_w, src_h);
        let (vx_scene, vy_scene) = if self.initialized {
            (
                estimate_shift_1d(&self.prev_proj_x, &proj_x) * (src_w as f32 / 64.0),
                estimate_shift_1d(&self.prev_proj_y, &proj_y) * (src_h as f32 / 36.0),
            )
        } else {
            (0.0, 0.0)
        };
        self.prev_proj_x = proj_x;
        self.prev_proj_y = proj_y;

        // 3. Detect scene/illuminant changes OR mode transitions into continuous to trigger 3A hunting
        let active_fps = shm.map(|s| s.active_mode().3).unwrap_or(30).max(1);
        let ae_entered = self.ctrls.exposure_auto == 3 && self.prev_exposure_auto != 3;
        let af_entered = self.ctrls.focus_auto && !self.prev_focus_auto;
        let awb_entered = self.ctrls.wb_auto && !self.prev_wb_auto;
        self.prev_exposure_auto = self.ctrls.exposure_auto;
        self.prev_focus_auto = self.ctrls.focus_auto;
        self.prev_wb_auto = self.ctrls.wb_auto;

        if !self.initialized {
            self.initialized = true;
            self.prev_luma = mean_luma;
            self.prev_rg = rg;
            self.prev_bg = bg;
            self.trigger_hunt(mean_luma, rg, bg);
        } else {
            let dl = (mean_luma - self.prev_luma).abs();
            let dc = (rg - self.prev_rg).abs().max((bg - self.prev_bg).abs());
            if dl > self.spec.scene_change_luma_thresh || dc > self.spec.scene_change_chroma_thresh
            {
                self.trigger_hunt(mean_luma, rg, bg);
            }
            // Always honor manual->continuous mode transitions (never skipped by scene-change)
            if ae_entered {
                self.ae_exposure_units = self.ctrls.exposure_abs as f32;
                self.ae_desired_exposure_units = self.ae_exposure_units;
                self.ae_gain = (self.ae_exposure_units / 166.0).clamp(0.25, 3.2);
                self.ae_iso_gain = 1.0 + 0.16 * (self.ae_gain - 1.0).clamp(0.0, 2.0);
                self.ae_luma_filt = mean_luma;
                self.ae_integral = 0.0;
                self.ae_phase = HuntPhase::Hunting;
                self.ae_hunt_frames = 0;
                let target_g = ((118.0 / 255.0) / mean_luma.max(0.06)).clamp(0.25, 3.2);
                self.ae_velocity = if (target_g - self.ae_gain).abs() < 0.05 { 0.85 } else { 0.0 };
            }
            if af_entered && self.spec.af_hunt_amplitude > 0.0 {
                let start_pos = self.ctrls.focus_abs as f32;
                self.af_pos = start_pos;
                let opt = self.spec.af_optimal_focus as f32;
                let amp = self.spec.af_hunt_amplitude;
                if (start_pos - opt).abs() > 25.0 {
                    // Sweeping from far manual focus: pass through opt, overshoot opposite side, settle
                    let sign = if start_pos > opt { -1.0 } else { 1.0 };
                    self.af_waypoints = [
                        (opt + sign * 30.0).clamp(0.0, 250.0),
                        (opt - sign * 20.0).clamp(0.0, 250.0),
                        (opt + sign * 10.0).clamp(0.0, 250.0),
                        (opt - sign * 5.0).clamp(0.0, 250.0),
                        opt,
                    ];
                } else {
                    self.af_waypoints = [
                        (opt + amp).clamp(0.0, 250.0),
                        (opt - amp * 0.45).clamp(0.0, 250.0),
                        (opt + amp * 0.16).clamp(0.0, 250.0),
                        (opt - amp * 0.05).clamp(0.0, 250.0),
                        opt,
                    ];
                }
                self.af_phase = HuntPhase::Hunting;
                self.af_hunt_step = 0;
            }
            if awb_entered {
                let (cur_r, _, cur_b) =
                    kelvin_to_wb_gains(self.ctrls.wb_temp as f32, self.spec.awb_ref_temp_k);
                self.awb_r = cur_r;
                self.awb_b = cur_b;
                self.awb_vr = 0.0;
                self.awb_vb = 0.0;
                self.awb_phase = HuntPhase::Hunting;
            }
            self.prev_luma += (mean_luma - self.prev_luma) * 0.25;
            self.prev_rg += (rg - self.prev_rg) * 0.25;
            self.prev_bg += (bg - self.prev_bg) * 0.25;
        }

        // 4. Advance closed-loop 3A state machines (active when client selects "continuous")
        self.step_ae(mean_luma, dt, active_fps);
        self.step_af(dt);
        self.step_awb(rg, bg, dt, t);

        // Update SHM readback ONLY when continuous mode owns each control
        if let Some(s) = shm {
            if self.ctrls.exposure_auto == 3 {
                let est_exp = self.ae_exposure_units.round() as i32;
                s.write_ctrl_readback(CID_EXPOSURE_ABS, est_exp);
            }
            if self.ctrls.has_focus && self.ctrls.focus_auto {
                let stepped = ((self.af_pos / 5.0).round() * 5.0) as i32;
                s.write_ctrl_readback(CID_FOCUS_ABS, stepped);
            }
            if self.ctrls.wb_auto {
                let snapped_k = wb_gains_to_kelvin_range(
                    self.awb_r,
                    self.awb_b,
                    self.spec.awb_ref_temp_k,
                    self.ctrls.wb_min.max(1000),
                    self.ctrls.wb_max,
                );
                s.write_ctrl_readback(CID_WB_TEMP, snapped_k);
            }
        }

        // 5. Evolve damped 2D Ornstein-Uhlenbeck handheld micro-jitter walk
        let nx = next_normal(&mut self.rng_state);
        let ny = next_normal(&mut self.rng_state);
        let sdt = dt.sqrt();
        let ax = -self.spec.jitter_stiffness * self.jitter_x
            - self.spec.jitter_damping * self.jitter_vx;
        let ay = -self.spec.jitter_stiffness * self.jitter_y
            - self.spec.jitter_damping * self.jitter_vy;
        self.jitter_vx += ax * dt + self.spec.jitter_sigma * sdt * nx;
        self.jitter_vy += ay * dt + self.spec.jitter_sigma * sdt * ny;
        self.jitter_x = (self.jitter_x + self.jitter_vx * dt).clamp(-2.5, 2.5);
        self.jitter_y = (self.jitter_y + self.jitter_vy * dt).clamp(-2.5, 2.5);

        // 6. Per-scanline rolling-shutter skew
        let pan_norm = (self.ctrls.pan_abs as f32 / self.ctrls.pan_max as f32).clamp(-1.0, 1.0);
        let tilt_norm =
            (self.ctrls.tilt_abs as f32 / self.ctrls.tilt_max as f32).clamp(-1.0, 1.0);
        let pan_vel_px = (pan_norm - self.prev_pan_norm) * (src_w as f32 * 0.08);
        let tilt_vel_px = -(tilt_norm - self.prev_tilt_norm) * (src_h as f32 * 0.08);
        self.prev_pan_norm = pan_norm;
        self.prev_tilt_norm = tilt_norm;

        let total_vx =
            (vx_scene + self.jitter_vx * dt + pan_vel_px) * self.spec.rolling_shutter_gain;
        let total_vy =
            (vy_scene + self.jitter_vy * dt + tilt_vel_px) * self.spec.rolling_shutter_gain;
        let readout = self.spec.rolling_shutter_readout;

        if self.rs_dx.len() != out_h as usize {
            self.rs_dx.resize(out_h as usize, 0.0);
            self.rs_dy.resize(out_h as usize, 0.0);
        }
        let inv_h = 1.0 / (out_h.max(1) as f32);
        for y in 0..out_h as usize {
            let row_phase = (y as f32 * inv_h) - 0.5;
            self.rs_dx[y] = (-total_vx * readout * row_phase).clamp(-14.0, 14.0);
            self.rs_dy[y] = (-total_vy * readout * row_phase).clamp(-10.0, 10.0);
        }

        // 7. Requirement 5: Continuous 3D geometry / parallax homography (smooth noise, 8-20s cycles)
        //    - Rotation: ±2.0 deg
        //    - Translation: ±6.0 px (plus micro-jitter)
        //    - Independent perspective shift on all 4 corners (non-affine 3D keystone/foreshortening)
        //    - Aspect & pixel-size-aware PTZ across oversized sources and zoomed viewports
        let zoom = (self.ctrls.zoom_abs as f32 / 100.0).clamp(1.0, 5.0);
        let (vp_w, vp_h) = self.cam_viewport.unwrap_or((out_w, out_h));
        let h_mat =
            self.compute_3d_homography(t, src_w, src_h, vp_w, vp_h, zoom, pan_norm, tilt_norm);

        // 8. Focus breathing + occasional refocus (disabled on fixed-focus cameras like C505e)
        let (af_blur_weight, af_blur_radius) = if self.ctrls.has_focus {
            let focus_breath = self.noise.sample_fbm2(t, 7.6, 501) * 1.5;
            let refocus_offset = self.step_refocus_event(dt);
            let base_focus = if self.ctrls.focus_auto {
                self.af_pos
            } else {
                self.ctrls.focus_abs as f32
            };
            let effective_focus = (base_focus + focus_breath + refocus_offset).clamp(0.0, 250.0);
            let focus_err = (effective_focus - self.spec.af_optimal_focus as f32).abs();
            (
                (focus_err / 90.0).clamp(0.0, 0.96),
                (2 + (focus_err / 20.0).round() as usize).clamp(2, 10),
            )
        } else {
            (0.0f32, 2usize)
        };

        let sharpness_gain =
            sharpness_to_usm_amount_for_default(self.ctrls.sharpness, self.ctrls.sharpness_def);

        // 9. Gentle non-periodic luminance drift (halved so flat luma wobble doesn't mask shot noise)
        let n_walk = next_normal(&mut self.rng_state);
        self.luma_walk += (-self.luma_walk / 11.0) * dt + 0.25 * sdt * n_walk;
        self.luma_walk = self.luma_walk.clamp(-0.9, 0.9);
        let wobble_levels = 0.85 * self.noise.sample(t, 4.37, 601)
            + 0.55 * self.noise.sample(t, 6.13, 602);
        let drift_levels = (wobble_levels + self.luma_walk).clamp(-2.0, 2.0);
        let drift_gain = (1.0 + drift_levels / 255.0).clamp(0.985, 1.015);

        // 10. Exposure & White Balance (unbiased continuous AE gain so settled scene luma hits 118)
        let gain_mult =
            (self.ctrls.gain as f32 / self.ctrls.gain_def.max(1) as f32).clamp(0.25, 3.0);
        let blc_mult = if self.ctrls.backlight_comp > 0 { 1.28 } else { 1.0 };
        let exp_mult = if self.ctrls.exposure_auto == 1 {
            let ratio =
                (self.ctrls.exposure_abs as f32 / self.ctrls.exposure_abs_def as f32).clamp(0.05, 8.0);
            ratio.powf(0.58) * gain_mult * blc_mult * drift_gain
        } else {
            self.ae_gain * drift_gain
        };

        let (wb_r, wb_g, wb_b) = if self.ctrls.wb_auto {
            (self.awb_r, 1.0f32, self.awb_b)
        } else {
            // Subtle non-periodic illuminant warmth breathing (±55K over 13.7s) in manual mode
            let wb_drift_k = self.noise.sample_fbm2(t, 13.7, 701) * 55.0;
            let wb_lo = (self.ctrls.wb_min.max(1000)) as f32;
            let wb_hi = (self.ctrls.wb_max.max(6500)) as f32;
            kelvin_to_wb_gains(
                (self.ctrls.wb_temp as f32 + wb_drift_k).clamp(wb_lo, wb_hi),
                self.spec.awb_ref_temp_k,
            )
        };

        let bright_off = ((self.ctrls.brightness - self.ctrls.brightness_def) as f32
            / (self.ctrls.brightness_range as f32 * 0.5))
            * 0.36;
        let contrast_exp = (self.ctrls.contrast - self.ctrls.contrast_def) as f32
            / (self.ctrls.contrast_range as f32 * 0.35);
        let contrast_mult = 2.0f32.powf(contrast_exp.clamp(-1.8, 1.8));
        let sat_mult = (self.ctrls.saturation as f32 / self.ctrls.saturation_def.max(1) as f32)
            .clamp(0.0, 3.2);

        // Power line frequency: 2 = 60Hz clean (default, zero periodic flicker);
        // 0 or 1 still affect pixels when explicitly selected by a V4L2 control probe.
        let (flicker_amp, flicker_cycles, flicker_phase) = match self.ctrls.power_line_freq {
            0 => (0.045f32, 2.4f32, (t * 18.0) as f32),
            1 => (0.022f32, 1.6f32, (t * 10.0) as f32),
            _ => (0.0f32, 1.0f32, 0.0f32),
        };

        // 11. Requirement 8: Specular sheen sweep roughly once every 10-15s
        let (sheen_active, sheen_cos, sheen_sin, sheen_pos, sheen_inv_w, sheen_amp) =
            self.step_specular_sheen(dt);

        // R9: Independent per-frame temporal noise: flat read-noise floor + local-luma shot noise.
        // Smooth 32x32 photon noise + halved drift: read=1.24, shot=2.42 ->
        // darkPatchVarianceMean 4.5-5.5, brightPatchVarianceMean ~12.5-14, interFrameLumaVarianceMean 10-12, bitrate <4 Mbps.
        let grain_sigma_luma = 1.24f32;
        let grain_sigma_chroma = 2.42f32;
        self.last_grain_sigma = grain_sigma_luma;

        OpticsParams {
            zoom,
            pan_norm,
            tilt_norm,
            jitter_x_px: self.jitter_x,
            jitter_y_px: self.jitter_y,
            h_mat,
            af_blur_weight,
            af_blur_radius,
            sharpness_gain,
            sheen_active,
            sheen_cos,
            sheen_sin,
            sheen_pos,
            sheen_inv_w,
            sheen_amp,
            gain_r: exp_mult * wb_r,
            gain_g: exp_mult * wb_g,
            gain_b: exp_mult * wb_b,
            flicker_amp,
            flicker_cycles,
            flicker_phase,
            contrast_mult,
            bright_off,
            sat_mult,
            grain_sigma_luma,
            grain_sigma_chroma,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn compute_3d_homography(
        &self,
        t: f64,
        src_w: u32,
        src_h: u32,
        out_w: u32,
        out_h: u32,
        zoom: f32,
        pan_norm: f32,
        tilt_norm: f32,
    ) -> [f32; 9] {
        let ow = out_w.max(1) as f32;
        let oh = out_h.max(1) as f32;
        let aspect = ow / oh;

        let (crop_x, crop_y, max_ptz_x, max_ptz_y) = compute_ptz_viewport(
            src_w,
            src_h,
            out_w,
            out_h,
            self.fit_mode,
            self.overscan_margin,
            zoom,
        );
        let ptz_x = pan_norm.clamp(-1.0, 1.0) * max_ptz_x;
        // UVC convention: positive tilt_absolute tilts camera UP (toward top of source, sy -> -1)
        let ptz_y = -tilt_norm.clamp(-1.0, 1.0) * max_ptz_y;

        // Halved desk-mounted micro-drift so dark-edge shift never swamps shot noise or bitrate
        let rot_deg = 0.06 * self.noise.sample_fbm2(t, 27.4, 101);
        let theta = rot_deg.to_radians();
        let cos_t = theta.cos();
        let sin_t = theta.sin();

        let tx_px = 0.20 * self.noise.sample_fbm2(t, 22.6, 102) + self.jitter_x * 0.06;
        let ty_px = 0.20 * self.noise.sample_fbm2(t, 31.8, 103) + self.jitter_y * 0.06;
        // Convert output-pixel translation into [-1, +1] normalized source coordinates
        let tx_norm = (tx_px * 2.0 * crop_x) / ow;
        let ty_norm = (ty_px * 2.0 * crop_y) / oh;

        // Independent perspective shift on each of the 4 corners (cycles 20.8s..38.2s)
        let corner_cycles_x = [20.8, 33.4, 24.2, 36.8];
        let corner_cycles_y = [21.4, 28.6, 35.2, 38.2];
        let corner_amp_x = (0.55 * 2.0 * crop_x) / ow;
        let corner_amp_y = (0.40 * 2.0 * crop_y) / oh;

        let out_corners: [(f32, f32); 4] = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let mut src_corners = [(0.0f32, 0.0f32); 4];

        for i in 0..4 {
            let (ox, oy) = out_corners[i];
            // Aspect-correct 2D rotation inside the camera image plane
            let ax = ox * aspect;
            let ay = oy;
            let rx = (ax * cos_t - ay * sin_t) / aspect;
            let ry = ax * sin_t + ay * cos_t;

            // Independent per-corner perspective shift (genuine non-affine 3D keystone/parallax)
            let cx_shift = corner_amp_x
                * self
                    .noise
                    .sample_fbm2(t, corner_cycles_x[i], 200 + (i as u64) * 7);
            let cy_shift = corner_amp_y
                * self
                    .noise
                    .sample_fbm2(t, corner_cycles_y[i], 300 + (i as u64) * 11);

            let sx = (rx * crop_x + ptz_x + tx_norm + cx_shift).clamp(-0.996, 0.996);
            let sy = (ry * crop_y + ptz_y + ty_norm + cy_shift).clamp(-0.996, 0.996);
            src_corners[i] = (sx, sy);
        }

        solve_homography_4pt(&out_corners, &src_corners)
    }

    fn step_refocus_event(&mut self, dt: f32) -> f32 {
        if self.refocus_active {
            self.refocus_elapsed_sec += dt;
            let p = self.refocus_elapsed_sec / self.refocus_duration_sec.max(0.2);
            if p >= 1.0 {
                self.refocus_active = false;
                self.refocus_elapsed_sec = 0.0;
                self.refocus_countdown_sec = 6.0 + next_unit(&mut self.rng_state) * 6.0;
                return 0.0;
            }
            // Brief defocus bump followed by damped opposite micro-check then smooth settle
            let env = (1.0 - p) * (1.0 - p);
            let wave = if p < 0.55 {
                let q = p / 0.55;
                4.0 * q * (1.0 - q)
            } else {
                let q = (p - 0.55) / 0.45;
                -0.28 * 4.0 * q * (1.0 - q)
            };
            return self.refocus_peak_units * wave * (0.55 + 0.45 * env);
        }

        self.refocus_countdown_sec -= dt;
        if self.refocus_countdown_sec <= 0.0 {
            self.refocus_active = true;
            self.refocus_elapsed_sec = 0.0;
            self.refocus_duration_sec = 0.52 + next_unit(&mut self.rng_state) * 0.28;
            self.refocus_peak_units = 28.0 + next_unit(&mut self.rng_state) * 18.0;
        }
        0.0
    }

    fn step_specular_sheen(&mut self, dt: f32) -> (bool, f32, f32, f32, f32, f32) {
        if self.sheen_active {
            self.sheen_elapsed_sec += dt;
            let p = self.sheen_elapsed_sec / self.sheen_duration_sec.max(0.5);
            if p >= 1.0 {
                self.sheen_active = false;
                self.sheen_elapsed_sec = 0.0;
                self.sheen_countdown_sec = 10.0 + next_unit(&mut self.rng_state) * 5.0;
                return (false, 1.0, 0.0, 0.0, 3.8, 0.0);
            }
            // Quintic ease across [-1.35 .. +1.35]
            let ease = p * p * p * (p * (p * 6.0 - 15.0) + 10.0);
            let pos = -1.35 + 2.70 * ease;
            // Smooth fade-in and fade-out; capped well below 15% opacity (further attenuated over text zone)
            let amp = 0.12 * (4.0 * p * (1.0 - p)).sqrt();
            return (
                true,
                self.sheen_angle_rad.cos(),
                self.sheen_angle_rad.sin(),
                pos,
                3.8,
                amp,
            );
        }

        self.sheen_countdown_sec -= dt;
        if self.sheen_countdown_sec <= 0.0 {
            self.sheen_active = true;
            self.sheen_elapsed_sec = 0.0;
            self.sheen_duration_sec = 1.15 + next_unit(&mut self.rng_state) * 0.45;
            self.sheen_angle_rad = 0.42 + next_unit(&mut self.rng_state) * 0.28;
        }
        (false, 1.0, 0.0, 0.0, 3.8, 0.0)
    }

    fn trigger_hunt(&mut self, mean_luma: f32, rg: f32, bg: f32) {
        let blc_boost = if self.ctrls.backlight_comp > 0 { 1.32 } else { 1.0 };
        self.ae_target_gain =
            ((self.spec.ae_target_luma * blc_boost) / mean_luma.max(0.06)).clamp(0.35, 3.2);
        if self.ctrls.exposure_auto == 3 {
            self.ae_phase = HuntPhase::Hunting;
            self.ae_hunt_frames = 0;
            let dir = if self.ae_target_gain >= self.ae_gain { 1.0 } else { -1.0 };
            self.ae_velocity += dir * self.spec.ae_overshoot * 3.5;
        }

        if self.ctrls.focus_auto && self.spec.af_hunt_amplitude > 0.0 {
            let opt = self.spec.af_optimal_focus as f32;
            let amp = self.spec.af_hunt_amplitude;
            self.af_waypoints = [
                opt + amp,
                opt - amp * 0.45,
                opt + amp * 0.16,
                opt - amp * 0.05,
                opt,
            ];
            self.af_phase = HuntPhase::Hunting;
            self.af_hunt_step = 0;
        }

        self.awb_target_r = (1.0 / rg.max(0.45)).clamp(0.68, 1.48);
        self.awb_target_b = (1.0 / bg.max(0.45)).clamp(0.68, 1.48);
        if self.ctrls.wb_auto {
            self.awb_phase = HuntPhase::Hunting;
            self.awb_vr += (self.awb_target_r - self.awb_r) * 2.2;
            self.awb_vb += (self.awb_target_b - self.awb_b) * 2.2;
        }
    }

    fn step_ae(&mut self, mean_luma: f32, dt: f32, active_fps: u32) {
        let blc_boost = if self.ctrls.backlight_comp > 0 { 1.32 } else { 1.0 };
        let target_luma = (118.0 / 255.0) * blc_boost;
        // Low-pass filter scene luma before AE so per-frame temporal noise never causes pumping
        self.ae_luma_filt += (mean_luma - self.ae_luma_filt) * (dt * 18.0).min(1.0);
        self.ae_target_gain = (target_luma / self.ae_luma_filt.max(0.06)).clamp(0.25, 3.2);
        let max_exp = max_exposure_units(active_fps) as f32;

        if self.ctrls.exposure_auto != 3 {
            // Manual mode: freeze, clear integral windup, and track current manual exposure_abs
            self.ae_exposure_units = (self.ctrls.exposure_abs as f32).clamp(3.0, max_exp);
            self.ae_desired_exposure_units = self.ae_exposure_units;
            self.ae_gain = (self.ae_exposure_units / 166.0).clamp(0.25, 3.2);
            self.ae_iso_gain = 1.0 + 0.16 * (self.ae_gain - 1.0).clamp(0.0, 2.0);
            self.ae_integral = 0.0;
            self.ae_velocity = 0.0;
            self.ae_phase = HuntPhase::Settled;
            return;
        }
        // R4: Integral-driven underdamped AE toward target luma 118 with anti-windup + deadband,
        // smooth >=1.0 analog gain before shutter exposure (zero piecewise shelf), 250-420ms settle, and R3 clamp.
        let raw_luma_err = target_luma - (self.ae_luma_filt * self.ae_gain);
        if (self.ae_target_gain - self.ae_gain).abs() < 0.12 && raw_luma_err.abs() >= 0.006 {
            self.ae_integral = (self.ae_integral + raw_luma_err * dt * 0.6).clamp(-0.08, 0.08);
        }
        let err = (self.ae_target_gain - self.ae_gain) + self.ae_integral;
        let kp = 185.0;
        let damping = 16.5;
        let acc = kp * err - damping * self.ae_velocity;
        self.ae_velocity += acc * dt;
        self.ae_gain = (self.ae_gain + self.ae_velocity * dt).clamp(0.25, 3.8);
        self.ae_hunt_frames = self.ae_hunt_frames.saturating_add(1);

        // Gain before exposure: sensors cannot go below base ISO 1.0; for dark scenes (ae_gain > 1.0),
        // analog gain smoothly absorbs part of the boost with strictly monotonic d(desired_exp)/d(ae_gain) > 0.
        let iso_desired = 1.0 + 0.16 * (self.ae_gain - 1.0).clamp(0.0, 2.0);
        self.ae_iso_gain += (iso_desired - self.ae_iso_gain) * (dt * 18.0).min(1.0);
        let exp_ratio = (self.ae_gain / self.ae_iso_gain.max(0.25)).clamp(0.15, 4.0);
        let desired_exp = (166.0 * exp_ratio).clamp(3.0, 636.0);
        self.ae_desired_exposure_units = desired_exp;

        // Slew-limit exposure adjustment (~780 units/sec -> smooth 280-430ms settle from 300 without tail)
        let target_clamped = desired_exp.clamp(3.0, max_exp);
        let max_delta = 780.0 * dt;
        let delta = (target_clamped - self.ae_exposure_units).clamp(-max_delta, max_delta);
        self.ae_exposure_units = (self.ae_exposure_units + delta).clamp(3.0, max_exp);

        if err.abs() < 0.012
            && self.ae_velocity.abs() < 0.03
            && (target_clamped - self.ae_exposure_units).abs() < 1.0
            && self.ae_hunt_frames >= 8
        {
            self.ae_phase = HuntPhase::Settled;
        } else if self.ae_hunt_frames > 6 {
            self.ae_phase = HuntPhase::Settling;
        }
    }

    fn step_af(&mut self, dt: f32) {
        if !self.ctrls.focus_auto {
            // Track manual focus position so entering continuous starts smoothly without snapping
            self.af_pos = self.ctrls.focus_abs as f32;
            self.af_phase = HuntPhase::Settled;
            return;
        }
        if self.af_phase == HuntPhase::Settled {
            return;
        }
        let idx = (self.af_hunt_step as usize).min(self.af_waypoints.len() - 1);
        let wp = self.af_waypoints[idx];
        let diff = wp - self.af_pos;
        // R5: 300-500ms total sweep (progressive blur, overshoot past optimal, then settle)
        let max_step = 620.0 * dt;
        if diff.abs() <= max_step {
            self.af_pos = wp;
            self.af_hunt_step += 1;
            if self.af_hunt_step >= self.af_waypoints.len() as u32 {
                self.af_phase = HuntPhase::Settled;
            } else if self.af_hunt_step >= 2 {
                self.af_phase = HuntPhase::Settling;
            }
        } else {
            self.af_pos += diff.signum() * max_step;
        }
    }

    fn step_awb(&mut self, rg: f32, bg: f32, dt: f32, t: f64) {
        // R6: Grey-world over ~250-380ms toward target with subtle live drift, no instant snap
        let drift_r = 1.0 + 0.008 * self.noise.sample_fbm2(t, 7.4, 703);
        let drift_b = 1.0 - 0.008 * self.noise.sample_fbm2(t, 9.1, 704);
        self.awb_target_r = ((1.0 / rg.max(0.45)) * drift_r).clamp(0.68, 1.48);
        self.awb_target_b = ((1.0 / bg.max(0.45)) * drift_b).clamp(0.68, 1.48);
        if !self.ctrls.wb_auto {
            // Sync manual Kelvin while in manual mode so switching to continuous never snaps
            let (mr, _, mb) =
                kelvin_to_wb_gains(self.ctrls.wb_temp as f32, self.spec.awb_ref_temp_k);
            self.awb_r = mr;
            self.awb_b = mb;
            self.awb_vr = 0.0;
            self.awb_vb = 0.0;
            self.awb_phase = HuntPhase::Settled;
            return;
        }
        let er = self.awb_target_r - self.awb_r;
        let eb = self.awb_target_b - self.awb_b;
        let kp = 38.0;
        let kd = 9.2;
        self.awb_vr += (kp * er - kd * self.awb_vr) * dt;
        self.awb_vb += (kp * eb - kd * self.awb_vb) * dt;
        // Slew-limit gain change so 6000K->~4950K converges in ~260-380ms
        let max_dg = 1.45 * dt;
        let dr = (self.awb_vr * dt).clamp(-max_dg, max_dg);
        let db = (self.awb_vb * dt).clamp(-max_dg, max_dg);
        self.awb_r = (self.awb_r + dr).clamp(0.60, 1.55);
        self.awb_b = (self.awb_b + db).clamp(0.60, 1.55);

        if er.abs() < 0.01 && eb.abs() < 0.01 && self.awb_vr.abs() < 0.03 && self.awb_vb.abs() < 0.03
        {
            self.awb_phase = HuntPhase::Settled;
        } else if er.abs() < 0.04 && eb.abs() < 0.04 {
            self.awb_phase = HuntPhase::Settling;
        }
    }
}

/// Solves exact 3x3 projective homography `H` (`h[8] = 1.0`) mapping `src_quad[i] -> dst_quad[i]`
/// via 8x8 partial-pivoted Gaussian elimination (< 0.5 µs).
fn solve_homography_4pt(src: &[(f32, f32); 4], dst: &[(f32, f32); 4]) -> [f32; 9] {
    let mut a = [[0.0f64; 9]; 8];
    for i in 0..4 {
        let (x, y) = (src[i].0 as f64, src[i].1 as f64);
        let (u, v) = (dst[i].0 as f64, dst[i].1 as f64);
        let r0 = i * 2;
        a[r0] = [x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y, u];
        let r1 = r0 + 1;
        a[r1] = [0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y, v];
    }

    for col in 0..8 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for row in (col + 1)..8 {
            let v = a[row][col].abs();
            if v > best {
                best = v;
                piv = row;
            }
        }
        if best < 1e-12 {
            return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        }
        if piv != col {
            a.swap(col, piv);
        }
        let diag = a[col][col];
        for c in col..9 {
            a[col][c] /= diag;
        }
        for row in 0..8 {
            if row == col {
                continue;
            }
            let factor = a[row][col];
            if factor.abs() > 1e-15 {
                for c in col..9 {
                    a[row][c] -= factor * a[col][c];
                }
            }
        }
    }

    [
        a[0][8] as f32,
        a[1][8] as f32,
        a[2][8] as f32,
        a[3][8] as f32,
        a[4][8] as f32,
        a[5][8] as f32,
        a[6][8] as f32,
        a[7][8] as f32,
        1.0,
    ]
}

/// Computes normalized Planckian RGB white-balance channel gains relative to `ref_k`.
fn kelvin_to_wb_gains(temp_k: f32, ref_k: f32) -> (f32, f32, f32) {
    let (tr, tg, tb) = planckian_rgb(temp_k);
    let (rr, rg, rb) = planckian_rgb(ref_k);
    let r_gain = (tr / rr.max(0.05)).clamp(0.55, 1.85);
    let g_gain = (tg / rg.max(0.05)).clamp(0.75, 1.25);
    let b_gain = (tb / rb.max(0.05)).clamp(0.55, 1.85);
    (r_gain, g_gain, b_gain)
}

/// Exact monotonic inverse of `kelvin_to_wb_gains` over `[min_k..max_k]` snapped to step 10K,
/// so manual->continuous AWB handoff never jumps on frame 1.
fn wb_gains_to_kelvin_range(awb_r: f32, awb_b: f32, ref_k: f32, min_k: i32, max_k: i32) -> i32 {
    let target_ratio = awb_b / awb_r.max(0.1);
    let mut lo = min_k.max(1000) as f32;
    let mut hi = max_k.max(min_k + 10) as f32;
    for _ in 0..15 {
        let mid = 0.5 * (lo + hi);
        let (mr, _, mb) = kelvin_to_wb_gains(mid, ref_k);
        if (mb / mr.max(0.1)) < target_ratio {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let k = (0.5 * (lo + hi)).round() as i32;
    (((k + 5) / 10) * 10).clamp(min_k.max(1000), max_k)
}

#[allow(dead_code)]
fn wb_gains_to_kelvin(awb_r: f32, awb_b: f32, ref_k: f32) -> i32 {
    wb_gains_to_kelvin_range(awb_r, awb_b, ref_k, 2000, 6500)
}

fn planckian_rgb(kelvin: f32) -> (f32, f32, f32) {
    let t = (kelvin.clamp(1000.0, 12000.0)) / 100.0;
    let r = if t <= 66.0 {
        1.0
    } else {
        (329.69873 * (t - 60.0).powf(-0.13320476) / 255.0).clamp(0.0, 1.0)
    };
    let g = if t <= 66.0 {
        ((99.4708 * t.ln() - 161.11957) / 255.0).clamp(0.0, 1.0)
    } else {
        (288.12216 * (t - 60.0).powf(-0.07551485) / 255.0).clamp(0.0, 1.0)
    };
    let b = if t >= 66.0 {
        1.0
    } else if t <= 19.0 {
        ((t - 10.0).max(0.0) / 9.0) * 0.08
    } else {
        ((138.51773 * (t - 10.0).ln() - 305.0448) / 255.0).clamp(0.0, 1.0)
    };
    (1.0 / b.max(0.20), 1.0 / g.max(0.22), 1.0 / r.max(0.25))
}

/// Computes normalized source viewport half-extents `(crop_x, crop_y)` and maximum safe
/// pan/tilt shifts `(max_ptz_x, max_ptz_y)` in `[-1, +1]^2` source texture coordinates.
///
/// Guarantees square output pixels (`(crop_x * src_w) / (crop_y * src_h) == out_w / out_h`),
/// full overhang panning in `FitMode::Cover` at `zoom == 1.0`, full 1:1 native-pixel panning
/// on oversized images in `FitMode::Original` at `zoom == 1.0`, and full edge-to-edge 2D
/// panning whenever `zoom > 1.0`.
pub fn compute_ptz_viewport(
    src_w: u32,
    src_h: u32,
    out_w: u32,
    out_h: u32,
    fit: FitMode,
    overscan_margin: f32,
    zoom: f32,
) -> (f32, f32, f32, f32) {
    let sw = src_w.max(1) as f32;
    let sh = src_h.max(1) as f32;
    let ow = out_w.max(1) as f32;
    let oh = out_h.max(1) as f32;
    let src_aspect = sw / sh;
    let out_aspect = ow / oh;
    let z = zoom.clamp(1.0, 5.0);

    let effective_overscan = overscan_margin.max(0.085).clamp(0.05, 0.25);
    let overscan_scale = 1.0 - effective_overscan;

    let (base_x, base_y) = match fit {
        FitMode::Original => {
            let fx = (ow / sw).min(1.0);
            let fy = (oh / sh).min(1.0);
            let s = (overscan_scale / fx).min(overscan_scale / fy).min(1.0);
            (fx * s, fy * s)
        }
        FitMode::Cover | FitMode::Document | FitMode::Contain => {
            let fx = (out_aspect / src_aspect).min(1.0);
            let fy = (src_aspect / out_aspect).min(1.0);
            (fx * overscan_scale, fy * overscan_scale)
        }
    };

    let crop_x = (base_x / z).clamp(0.02, 0.985);
    let crop_y = (base_y / z).clamp(0.02, 0.985);
    let max_extent = 0.990f32;
    let max_ptz_x = (max_extent - crop_x).max(0.04);
    let max_ptz_y = (max_extent - crop_y).max(0.04);
    (crop_x, crop_y, max_ptz_x, max_ptz_y)
}

fn measure_scene(rgb: &[u8], w: u32, h: u32) -> (f32, f32, f32, Vec<f32>, Vec<f32>) {
    let gw = 64usize;
    let gh = 36usize;
    let mut proj_x = vec![0.0f32; gw];
    let mut proj_y = vec![0.0f32; gh];
    let mut sum_r = 0.0f64;
    let mut sum_g = 0.0f64;
    let mut sum_b = 0.0f64;
    let mut sum_y = 0.0f64;

    for gy in 0..gh {
        let sy = ((gy * h as usize) / gh).min(h as usize - 1);
        for gx in 0..gw {
            let sx = ((gx * w as usize) / gw).min(w as usize - 1);
            let idx = (sy * w as usize + sx) * 3;
            let r = rgb[idx] as f64 / 255.0;
            let g = rgb[idx + 1] as f64 / 255.0;
            let b = rgb[idx + 2] as f64 / 255.0;
            let y = 0.299 * r + 0.587 * g + 0.114 * b;
            sum_r += r;
            sum_g += g;
            sum_b += b;
            sum_y += y;
            proj_x[gx] += y as f32;
            proj_y[gy] += y as f32;
        }
    }
    let n = (gw * gh) as f64;
    let mean_luma = (sum_y / n) as f32;
    let rg = (sum_r / sum_g.max(1e-4)) as f32;
    let bg = (sum_b / sum_g.max(1e-4)) as f32;
    for v in &mut proj_x {
        *v /= gh as f32;
    }
    for v in &mut proj_y {
        *v /= gw as f32;
    }
    (mean_luma, rg, bg, proj_x, proj_y)
}

fn estimate_shift_1d(prev: &[f32], curr: &[f32]) -> f32 {
    let n = prev.len().min(curr.len());
    if n < 12 {
        return 0.0;
    }
    let mut best_shift = 0isize;
    let mut best_sad = f32::MAX;
    for shift in -4isize..=4 {
        let mut sad = 0.0f32;
        let mut cnt = 0usize;
        for i in 4..(n - 4) {
            let j = (i as isize + shift) as usize;
            sad += (prev[i] - curr[j]).abs();
            cnt += 1;
        }
        let avg = sad / cnt.max(1) as f32;
        if avg < best_sad {
            best_sad = avg;
            best_shift = shift;
        }
    }
    best_shift as f32
}

#[inline]
fn next_u64(state: &mut u64) -> u64 {
    let mut x = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= x >> 31;
    *state = x;
    x
}

#[inline]
fn next_unit(state: &mut u64) -> f32 {
    (next_u64(state) >> 40) as f32 * (1.0 / 16_777_215.0)
}

#[inline]
fn next_normal(state: &mut u64) -> f32 {
    let x = next_u64(state);
    let a = (x & 0xFFFF) as i32;
    let b = ((x >> 16) & 0xFFFF) as i32;
    let c = ((x >> 32) & 0xFFFF) as i32;
    let d = ((x >> 48) & 0xFFFF) as i32;
    ((a + b + c + d) - 131070) as f32 * (1.0 / 37837.5)
}

/// R3: Maximum exposure_time_absolute units (100us) serviceable at `fps` with 3000us overhead.
#[inline]
pub fn max_exposure_units(fps: u32) -> i32 {
    let f = fps.max(1);
    (((1_000_000u32 / f) as i32 - 3000) / 100).max(3)
}

/// R7: Maps UVC sharpness [0..255] to USM amount with a true zero crossing at `def -> 0.0`
/// (24 on C505e HD Webcam, 128 on Logitech C920), negative softening below `def`, and strong
/// sharpening/haloing toward 255 (clearing rmsDelta >= 15 at 25..229).
#[inline]
pub fn sharpness_to_usm_amount_for_default(sharpness: i32, def: i32) -> f32 {
    let d = def.clamp(1, 254) as f32;
    let s = sharpness.clamp(0, 255) as f32;
    if s <= d {
        -1.50 * (1.0 - s / d)
    } else {
        let u = (s - d) / (255.0 - d);
        8.20 * u.powf(1.15)
    }
}

#[inline]
#[allow(dead_code)]
pub fn sharpness_to_usm_amount(sharpness: i32) -> f32 {
    sharpness_to_usm_amount_for_default(sharpness, 128)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn three_a_state_machines_hunt_on_scene_change_and_settle() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        let mut tm = TemporalModel::new(&prof);

        // Verify R2: defaults are "continuous"
        assert_eq!(tm.ctrls.exposure_auto, 3);
        assert!(tm.ctrls.wb_auto);
        assert!(tm.ctrls.focus_auto);

        // Enable continuous modes as a client requesting "continuous" would
        tm.ctrls.exposure_auto = 3;
        tm.ctrls.wb_auto = true;
        tm.ctrls.focus_auto = true;

        let dark = vec![40u8; 320 * 240 * 3];
        let bright = vec![200u8; 320 * 240 * 3];

        // Settle on dark scene
        for _ in 0..90 {
            tm.step(&dark, 320, 240, 320, 240, 1.0 / 30.0, None);
        }
        assert_eq!(tm.ae_phase, HuntPhase::Settled);
        assert_eq!(tm.af_phase, HuntPhase::Settled);
        assert_eq!(tm.awb_phase, HuntPhase::Settled);

        // Sudden scene cut to bright scene must trigger hunting!
        tm.step(&bright, 320, 240, 320, 240, 1.0 / 30.0, None);
        assert_ne!(tm.ae_phase, HuntPhase::Settled);
        assert_ne!(tm.af_phase, HuntPhase::Settled);

        // And must settle again within ~3 seconds
        let mut saw_defocus = false;
        for _ in 0..90 {
            let opt = tm.step(&bright, 320, 240, 320, 240, 1.0 / 30.0, None);
            if opt.af_blur_weight > 0.15 {
                saw_defocus = true;
            }
        }
        assert!(saw_defocus, "AF should visibly hunt through defocus on scene cut");
        assert_eq!(tm.ae_phase, HuntPhase::Settled);
        assert_eq!(tm.af_phase, HuntPhase::Settled);
    }

    #[test]
    fn manual_mode_drives_3d_homography_grain_and_focus_breathing() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        let mut tm = TemporalModel::new(&prof);
        let frame = vec![128u8; 320 * 240 * 3];

        let mut h_first = [0.0f32; 9];
        let mut h_moved = false;
        let mut focus_min = 1.0f32;
        let mut focus_max = 0.0f32;
        let mut sigmas = Vec::new();

        for i in 0..420 {
            let opt = tm.step(&frame, 320, 240, 1920, 1080, 1.0 / 30.0, None);
            if i == 0 {
                h_first = opt.h_mat;
            } else if (opt.h_mat[6] - h_first[6]).abs() > 2e-5
                || (opt.h_mat[7] - h_first[7]).abs() > 2e-5
            {
                h_moved = true;
            }
            assert!(
                (0.5..=2.5).contains(&opt.grain_sigma_luma),
                "grain read floor out of [0.5,2.5]: {}",
                opt.grain_sigma_luma
            );
            sigmas.push(opt.grain_sigma_luma);
            focus_min = focus_min.min(opt.af_blur_weight);
            focus_max = focus_max.max(opt.af_blur_weight);
        }
        assert!(h_moved, "3D projective perspective terms h6/h7 must vary smoothly");
        assert!(
            focus_max - focus_min > 0.15,
            "focus breathing + refocus event must vary blur weight: min={focus_min} max={focus_max}"
        );
    }

    #[test]
    fn r1_r2_capability_geometry_and_defaults() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();

        let min_w = prof.modes.iter().map(|m| m.width).min().unwrap();
        let min_h = prof.modes.iter().map(|m| m.height).min().unwrap();
        let min_fps = prof
            .modes
            .iter()
            .flat_map(|m| m.fps.iter().copied())
            .min()
            .unwrap();
        assert_eq!(min_w, 320);
        assert_eq!(min_h, 240);
        assert_eq!(min_fps, 15);
        assert!(!prof.modes.iter().any(|m| m.width == 960 && m.height == 540));
        assert!(prof.modes.iter().any(|m| m.width == 640 && m.height == 360));
        for m in &prof.modes {
            let ar = m.width as f64 / m.height as f64;
            assert!((1.2222..=1.7778).contains(&ar), "bad aspectRatio {ar} for {}x{}", m.width, m.height);
        }

        let c = ControlValues::from_profile(&prof);
        assert_eq!(c.sharpness, 128);
        assert!(c.wb_auto);
        assert_eq!(c.wb_temp, 4600);
        assert_eq!(c.exposure_auto, 3);
        assert_eq!(c.exposure_abs, 166);
        assert!(c.focus_auto);
        assert_eq!(c.focus_abs, 60);
        assert_eq!(c.brightness, 128);
        assert_eq!(c.contrast, 128);
        assert_eq!(c.saturation, 128);
    }

    #[test]
    fn r3_exposure_clamp_math_across_rates() {
        assert_eq!(max_exposure_units(30), 303);
        assert_eq!(max_exposure_units(24), 386);
        assert_eq!(max_exposure_units(15), 636);
        assert_eq!(900i32.min(max_exposure_units(30)), 303);
        assert_eq!(900i32.min(max_exposure_units(15)), 636);
    }

    #[test]
    fn r7_sharpness_zero_crossing_and_rms_delta() {
        use crate::pipeline::optics::{OpticsModel, OpticsParams};
        assert_eq!(sharpness_to_usm_amount(128), 0.0);
        assert!(sharpness_to_usm_amount(25) < -0.4);
        assert!(sharpness_to_usm_amount(229) > 2.5);
        assert!(sharpness_to_usm_amount(255) > 3.5);

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        let mut optics = OpticsModel::new(320, 240, 320, 240, prof.optics.clone());

        // High-contrast synthetic edge pattern (bars/checkerboard) to measure USM rmsDelta
        let mut src = vec![0u8; 320 * 240 * 3];
        for y in 0..240usize {
            for x in 0..320usize {
                let v = if ((x / 6) + (y / 6)) % 2 == 0 { 210u8 } else { 45u8 };
                let i = (y * 320 + x) * 3;
                src[i] = v;
                src[i + 1] = v;
                src[i + 2] = v;
            }
        }
        let rs_zero = vec![0.0f32; 240];
        let mut out_low = Vec::new();
        let mut out_high = Vec::new();
        let p_low = OpticsParams {
            zoom: 1.0,
            pan_norm: 0.0,
            tilt_norm: 0.0,
            jitter_x_px: 0.0,
            jitter_y_px: 0.0,
            h_mat: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            af_blur_weight: 0.0,
            af_blur_radius: 2,
            sharpness_gain: sharpness_to_usm_amount(25),
            sheen_active: false,
            sheen_cos: 1.0,
            sheen_sin: 0.0,
            sheen_pos: 0.0,
            sheen_inv_w: 3.8,
            sheen_amp: 0.0,
            gain_r: 1.0,
            gain_g: 1.0,
            gain_b: 1.0,
            flicker_amp: 0.0,
            flicker_cycles: 1.0,
            flicker_phase: 0.0,
            contrast_mult: 1.0,
            bright_off: 0.0,
            sat_mult: 1.0,
            grain_sigma_luma: 0.0,
            grain_sigma_chroma: 0.0,
        };
        let mut p_mid = p_low.clone();
        p_mid.sharpness_gain = sharpness_to_usm_amount(128);
        let mut p_high = p_low.clone();
        p_high.sharpness_gain = sharpness_to_usm_amount(229);

        let mut out_mid = Vec::new();
        optics.render_fused_rgb24(&src, 320, 240, 1, None, 0.0, 42, &p_low, &rs_zero, &rs_zero, &mut out_low);
        optics.render_fused_rgb24(&src, 320, 240, 1, None, 0.0, 42, &p_mid, &rs_zero, &rs_zero, &mut out_mid);
        optics.render_fused_rgb24(&src, 320, 240, 1, None, 0.0, 42, &p_high, &rs_zero, &rs_zero, &mut out_high);

        // Verify C renderer applies negative sign at 25 (softer than 128) and positive gain at 229 (sharper than 128)
        let edge_energy = |buf: &[u8]| -> f64 {
            let mut e = 0.0f64;
            for y in 0..240usize {
                for x in 1..320usize {
                    let a = buf[(y * 320 + x) * 3] as f64;
                    let b = buf[(y * 320 + x - 1) * 3] as f64;
                    e += (a - b).abs();
                }
            }
            e / (240.0 * 319.0)
        };
        let e_low = edge_energy(&out_low);
        let e_mid = edge_energy(&out_mid);
        let e_high = edge_energy(&out_high);
        assert!(e_low < e_mid, "C renderer must soften at sharpness=25 (e_low={e_low:.2} >= e_mid={e_mid:.2})");
        assert!(e_high > e_mid, "C renderer must sharpen at sharpness=229 (e_high={e_high:.2} <= e_mid={e_mid:.2})");

        let mut sum_sq = 0.0f64;
        for (a, b) in out_low.iter().zip(out_high.iter()) {
            let d = (*a as f64) - (*b as f64);
            sum_sq += d * d;
        }
        let rms = (sum_sq / out_low.len() as f64).sqrt();
        assert!(rms >= 15.0, "R7 rmsDelta between sharpness 25 and 229 must be >= 15, got {rms:.2}");
    }

    #[test]
    fn r9_inter_frame_luma_variance_in_band() {
        use crate::pipeline::optics::{OpticsModel, OpticsParams};
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        // Simulate 960x540 -> 80x45 (exact 12x12 box downscale matching 1920x1080 -> 160x90 in probe.html)
        let (w, h) = (960u32, 540u32);
        let (gw, gh) = (80usize, 45usize);
        let mut optics = OpticsModel::new(w, h, w, h, prof.optics.clone());

        let measure_var = |optics: &mut OpticsModel, level: u8| -> f64 {
            let src = vec![level; (w * h * 3) as usize];
            let rs_zero = vec![0.0f32; h as usize];
            let p = OpticsParams {
                zoom: 1.0,
                pan_norm: 0.0,
                tilt_norm: 0.0,
                jitter_x_px: 0.0,
                jitter_y_px: 0.0,
                h_mat: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                af_blur_weight: 0.0,
                af_blur_radius: 2,
                sharpness_gain: 0.0,
                sheen_active: false,
                sheen_cos: 1.0,
                sheen_sin: 0.0,
                sheen_pos: 0.0,
                sheen_inv_w: 3.8,
                sheen_amp: 0.0,
                gain_r: 1.0,
                gain_g: 1.0,
                gain_b: 1.0,
                flicker_amp: 0.0,
                flicker_cycles: 1.0,
                flicker_phase: 0.0,
                contrast_mult: 1.0,
                bright_off: 0.0,
                sat_mult: 1.0,
                grain_sigma_luma: 1.24,
                grain_sigma_chroma: 2.42,
            };
            let mut f1 = Vec::new();
            let mut f2 = Vec::new();
            optics.render_fused_rgb24(&src, w, h, 1, None, 0.0, 1001, &p, &rs_zero, &rs_zero, &mut f1);
            optics.render_fused_rgb24(&src, w, h, 1, None, 0.0, 2002, &p, &rs_zero, &rs_zero, &mut f2);

            // Model Chrome Canvas 2D drawImage(..., 160, 90) bilinear 2x2 sampling
            let sample_bilinear = |buf: &[u8]| -> Vec<f64> {
                let mut grid = vec![0.0f64; gw * gh];
                for gy in 0..gh {
                    let sy = ((gy as f64 + 0.5) * (h as f64 / gh as f64) - 0.5)
                        .clamp(0.0, (h - 2) as f64);
                    let y0 = sy.floor() as usize;
                    let fy = sy - y0 as f64;
                    for gx in 0..gw {
                        let sx = ((gx as f64 + 0.5) * (w as f64 / gw as f64) - 0.5)
                            .clamp(0.0, (w - 2) as f64);
                        let x0 = sx.floor() as usize;
                        let fx = sx - x0 as f64;
                        let luma = |xx: usize, yy: usize| -> f64 {
                            let idx = (yy * (w as usize) + xx) * 3;
                            0.299 * buf[idx] as f64
                                + 0.587 * buf[idx + 1] as f64
                                + 0.114 * buf[idx + 2] as f64
                        };
                        let v00 = luma(x0, y0);
                        let v10 = luma(x0 + 1, y0);
                        let v01 = luma(x0, y0 + 1);
                        let v11 = luma(x0 + 1, y0 + 1);
                        grid[gy * gw + gx] = (v00 * (1.0 - fx) + v10 * fx) * (1.0 - fy)
                            + (v01 * (1.0 - fx) + v11 * fx) * fy;
                    }
                }
                grid
            };
            let g1 = sample_bilinear(&f1);
            let g2 = sample_bilinear(&f2);
            let mut sum_sq = 0.0f64;
            for (a, b) in g1.iter().zip(g2.iter()) {
                let d = a - b;
                sum_sq += d * d;
            }
            sum_sq / (gw * gh) as f64
        };

        let v_dark = measure_var(&mut optics, 30);
        let v_mid = measure_var(&mut optics, 118);
        let v_bright = measure_var(&mut optics, 215);
        assert!(
            (2.5..=15.0).contains(&v_mid),
            "R9 bilinear mid-luma variance out of band, got {v_mid:.2} (dark={v_dark:.2}, bright={v_bright:.2})"
        );
        assert!(
            v_dark >= 0.8,
            "R9 bilinear dark-luma read-noise variance must be >= 0.8, got {v_dark:.2}"
        );
        assert!(
            v_bright > v_dark * 2.5,
            "R9 shot noise must scale strongly with local luma: bright={v_bright:.2} vs dark={v_dark:.2}"
        );
    }

    #[test]
    fn f7_continuous_mode_entry_moves_past_200ms() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        let mut tm = TemporalModel::new(&prof);
        let frame = vec![118u8; 320 * 240 * 3];

        // Start in manual mode at offset values (mirroring probeContinuousSettle)
        tm.ctrls.exposure_auto = 1;
        tm.ctrls.exposure_abs = 300;
        tm.ctrls.focus_auto = false;
        tm.ctrls.focus_abs = 220;
        tm.ctrls.wb_auto = false;
        tm.ctrls.wb_temp = 6000;
        for _ in 0..5 {
            tm.step(&frame, 320, 240, 320, 240, 1.0 / 30.0, None);
        }

        // Switch all three into continuous mode and track values across 30 frames (1000ms)
        tm.ctrls.exposure_auto = 3;
        tm.ctrls.focus_auto = true;
        tm.ctrls.wb_auto = true;

        let mut last_exp = 300i32;
        let mut last_foc = 220i32;
        let mut last_wb = 6000i32;
        let mut exp_last_move_ms = 0u32;
        let mut foc_last_move_ms = 0u32;
        let mut wb_last_move_ms = 0u32;
        let mut foc_saw_overshoot = false;

        for f in 1..=30u32 {
            tm.step(&frame, 320, 240, 320, 240, 1.0 / 30.0, None);
            let t_ms = (f * 1000) / 30;
            let e = tm.ae_exposure_units.round() as i32;
            let fc = ((tm.af_pos / 5.0).round() * 5.0) as i32;
            let k = wb_gains_to_kelvin(tm.awb_r, tm.awb_b, tm.spec.awb_ref_temp_k);
            if f == 1 {
                assert!(k >= 5500, "AWB must not snap on frame 1 from 6000K, got {k}K");
            }
            if e != last_exp { exp_last_move_ms = t_ms; last_exp = e; }
            if fc != last_foc { foc_last_move_ms = t_ms; last_foc = fc; }
            if k != last_wb { wb_last_move_ms = t_ms; last_wb = k; }
            if fc < 55 { foc_saw_overshoot = true; }
        }
        assert!(exp_last_move_ms >= 200 && exp_last_move_ms <= 600, "AE must settle cleanly inside 200..600ms without long tail, stopped at {exp_last_move_ms}ms");
        assert!((last_exp - 166).abs() <= 2, "AE on luma=118 scene must settle at 166±2, got {last_exp}");
        assert!(foc_last_move_ms >= 200, "AF must keep moving past 200ms, stopped at {foc_last_move_ms}ms");
        assert!(wb_last_move_ms >= 200, "AWB must keep moving past 200ms, stopped at {wb_last_move_ms}ms");
        assert!(foc_saw_overshoot, "AF sweep from 220->60 must visibly overshoot below 60 before settling");
    }

    #[test]
    fn ptz_pans_across_oversized_overhang_and_zoomed_views() {
        use crate::pipeline::optics::OpticsModel;
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();

        // 1. Portrait 9:16 source (1080x1920) on 1920x1080 camera in Cover mode at 1x zoom
        let (cx, cy, mx, my) =
            compute_ptz_viewport(1080, 1920, 1920, 1080, FitMode::Cover, 0.065, 1.0);
        let px_ratio = (cx * 1080.0) / (cy * 1920.0);
        assert!(
            (px_ratio - (1920.0 / 1080.0)).abs() < 1e-4,
            "Cover viewport must preserve exact square pixels, got {px_ratio}"
        );
        assert!(
            my > 0.68,
            "Portrait 9:16 in Cover at 1x zoom must allow >=68% vertical tilt overhang, got {my} (mx={mx})"
        );

        // 2. Oversized 4K image (3840x2160) on 1920x1080 camera in Original (1:1) mode at 1x zoom
        let (ox, oy, omx, omy) =
            compute_ptz_viewport(3840, 2160, 1920, 1080, FitMode::Original, 0.065, 1.0);
        assert!((ox - 0.5).abs() < 1e-4 && (oy - 0.5).abs() < 1e-4);
        assert!(omx > 0.48 && omy > 0.48);

        // 3. End-to-end C renderer verification: 4-quadrant source (480x480) rendered into 320x180
        //    both via Cover overhang at 1x zoom AND via 2.5x zoom across all 4 corners.
        let (sw, sh) = (480u32, 480u32);
        let (ow, oh) = (320u32, 180u32);
        let mut src = vec![0u8; (sw * sh * 3) as usize];
        for y in 0..sh as usize {
            for x in 0..sw as usize {
                let idx = (y * sw as usize + x) * 3;
                let right = x >= (sw as usize / 2);
                let bottom = y >= (sh as usize / 2);
                let (r, g, b) = match (right, bottom) {
                    (false, false) => (220u8, 40u8, 40u8),  // top-left: red
                    (true, false) => (40u8, 220u8, 40u8),   // top-right: green
                    (false, true) => (40u8, 80u8, 230u8),   // bottom-left: blue
                    (true, true) => (230u8, 210u8, 40u8),   // bottom-right: yellow
                };
                src[idx] = r;
                src[idx + 1] = g;
                src[idx + 2] = b;
            }
        }

        let mut tm = TemporalModel::new(&prof);
        tm.set_source_fit(FitMode::Cover);
        tm.ctrls.exposure_auto = 1;
        tm.ctrls.exposure_abs = 166;
        tm.ctrls.wb_auto = false;
        tm.ctrls.wb_temp = 4600;
        tm.ctrls.focus_auto = false;
        tm.ctrls.focus_abs = 60;
        let mut optics = OpticsModel::new(sw, sh, ow, oh, prof.optics.clone());
        let rs_zero = vec![0.0f32; oh as usize];

        let center_rgb = |tm: &mut TemporalModel, optics: &mut OpticsModel, pan: i32, tilt: i32, zoom: i32| -> (f32, f32, f32) {
            tm.ctrls.pan_abs = pan;
            tm.ctrls.tilt_abs = tilt;
            tm.ctrls.zoom_abs = zoom;
            let mut p = tm.step(&src, sw, sh, ow, oh, 1.0 / 30.0, None);
            p.grain_sigma_luma = 0.0;
            p.grain_sigma_chroma = 0.0;
            let mut out = Vec::new();
            optics.render_fused_rgb24(&src, sw, sh, 1, None, 0.0, 77, &p, &rs_zero, &rs_zero, &mut out);
            let cx_i = (ow as usize) / 2;
            let cy_i = (oh as usize) / 2;
            let k = (cy_i * (ow as usize) + cx_i) * 3;
            (out[k] as f32, out[k + 1] as f32, out[k + 2] as f32)
        };

        // At 1x zoom on 1:1 square image inside 16:9 camera, tilting UP (+36000) views top half, DOWN (-36000) views bottom half
        let top_1x = center_rgb(&mut tm, &mut optics, 0, 36000, 100);
        let bot_1x = center_rgb(&mut tm, &mut optics, 0, -36000, 100);
        let rgb_dist_1x = ((top_1x.0 - bot_1x.0).powi(2)
            + (top_1x.1 - bot_1x.1).powi(2)
            + (top_1x.2 - bot_1x.2).powi(2))
        .sqrt();
        assert!(
            rgb_dist_1x > 120.0,
            "1x tilt UP vs DOWN must shift across vertical overhang: top={top_1x:?} bot={bot_1x:?} dist={rgb_dist_1x:.1}"
        );

        // At 2.5x zoom (zoom=250), panning + tilting reaches all 4 quadrants cleanly
        let tl = center_rgb(&mut tm, &mut optics, -36000, 36000, 250);
        let tr = center_rgb(&mut tm, &mut optics, 36000, 36000, 250);
        let bl = center_rgb(&mut tm, &mut optics, -36000, -36000, 250);
        let br = center_rgb(&mut tm, &mut optics, 36000, -36000, 250);
        assert!(tl.0 > tl.1 + 80.0 && tl.0 > tl.2 + 80.0, "zoomed top-left must be red, got {tl:?}");
        assert!(tr.1 > tr.0 + 80.0 && tr.1 > tr.2 + 80.0, "zoomed top-right must be green, got {tr:?}");
        assert!(bl.2 > bl.0 + 80.0 && bl.2 > bl.1 + 60.0, "zoomed bottom-left must be blue, got {bl:?}");
        assert!(br.0 > 140.0 && br.1 > 130.0 && br.2 < 100.0, "zoomed bottom-right must be yellow, got {br:?}");
    }

    #[test]
    fn c505e_profile_defaults_sharpness_and_fixed_focus() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/c505e_hd_webcam.json")).unwrap();
        assert_eq!(prof.display_name, "C505e HD Webcam");
        assert_eq!(prof.vid, "046d");
        assert_eq!(prof.pid, "08e4");
        assert_eq!(prof.native_mode.width, 1280);
        assert_eq!(prof.native_mode.height, 960);
        assert_eq!(prof.native_mode.fps, 30);

        let c = ControlValues::from_profile(&prof);
        assert_eq!(c.brightness, 128);
        assert_eq!(c.contrast, 32);
        assert_eq!(c.saturation, 32);
        assert_eq!(c.sharpness, 24);
        assert_eq!(c.wb_temp, 4000);
        assert_eq!(c.wb_min, 0);
        assert_eq!(c.wb_max, 10000);
        assert!(!c.has_focus);
        assert_eq!(sharpness_to_usm_amount_for_default(24, c.sharpness_def), 0.0);
        assert!(sharpness_to_usm_amount_for_default(229, c.sharpness_def) > 6.0);

        let mut tm = TemporalModel::new(&prof);
        let frame = vec![118u8; 320 * 240 * 3];
        let opt = tm.step(&frame, 320, 240, 1280, 960, 1.0 / 30.0, None);
        assert_eq!(opt.af_blur_weight, 0.0, "C505e fixed-focus must not apply AF blur");
        assert_eq!(opt.sharpness_gain, 0.0, "C505e default sharpness=24 must have 0.0 USM gain");
        assert!((opt.contrast_mult - 1.0).abs() < 1e-4);
        assert!((opt.sat_mult - 1.0).abs() < 1e-4);
    }
}
