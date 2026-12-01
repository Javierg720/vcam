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
    pub exposure_auto: i32, // 1 = Manual, 3 = Aperture Priority (continuous)
    pub exposure_abs: i32,
    pub exposure_abs_def: i32,
    pub exposure_dyn_fps: bool,
    pub pan_abs: i32,
    pub pan_max: i32,
    pub tilt_abs: i32,
    pub tilt_max: i32,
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
        let (wba_d, _, _) = get("white_balance_automatic", 0, 0, 1);
        let (wbt_d, _, _) = get("white_balance_temperature", 4000, 2000, 6500);
        let (ea_d, _, _) = get("auto_exposure", 1, 0, 3);
        let (ex_d, _, _) = get("exposure_time_absolute", 250, 3, 2047);
        let (ed_d, _, _) = get("exposure_dynamic_framerate", 1, 0, 1);
        let (pn_d, _, pn_mx) = get("pan_absolute", 0, -36000, 36000);
        let (tl_d, _, tl_mx) = get("tilt_absolute", 0, -36000, 36000);
        let (fa_d, _, _) = get("focus_automatic_continuous", 0, 0, 1);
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
            exposure_auto: ea_d,
            exposure_abs: ex_d.max(1),
            exposure_abs_def: ex_d.max(1),
            exposure_dyn_fps: ed_d != 0,
            pan_abs: pn_d,
            pan_max: pn_mx.max(1),
            tilt_abs: tl_d,
            tilt_max: tl_mx.max(1),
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
    ae_target_gain: f32,
    ae_hunt_frames: u32,

    // AF state machine (active when focusMode == "continuous")
    pub af_phase: HuntPhase,
    pub af_pos: f32,
    af_hunt_step: u32,
    af_waypoints: [f32; 5],

    // AWB state machine (active when whiteBalanceMode == "continuous")
    pub awb_phase: HuntPhase,
    pub awb_r: f32,
    pub awb_b: f32,
    awb_vr: f32,
    awb_vb: f32,
    awb_target_r: f32,
    awb_target_b: f32,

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
            ae_target_gain: 1.0,
            ae_hunt_frames: 0,
            af_phase: HuntPhase::Settled,
            af_pos: opt_focus,
            af_hunt_step: 0,
            af_waypoints: [opt_focus; 5],
            awb_phase: HuntPhase::Settled,
            awb_r: 1.0,
            awb_b: 1.0,
            awb_vr: 0.0,
            awb_vb: 0.0,
            awb_target_r: 1.0,
            awb_target_b: 1.0,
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
            elapsed_sec: 0.0,
        }
    }

    pub fn notify_source_changed(&mut self) {
        self.initialized = false;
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

        // 3. Detect scene/illuminant changes to trigger continuous 3A hunting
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
            self.prev_luma += (mean_luma - self.prev_luma) * 0.25;
            self.prev_rg += (rg - self.prev_rg) * 0.25;
            self.prev_bg += (bg - self.prev_bg) * 0.25;
        }

        // 4. Advance closed-loop 3A state machines (active when client selects "continuous")
        self.step_ae(mean_luma, dt);
        self.step_af(dt);
        self.step_awb(rg, bg, dt);

        // Update SHM readback ONLY when continuous mode owns each control
        if let Some(s) = shm {
            if self.ctrls.exposure_auto == 3 {
                let est_exp = (self.ctrls.exposure_abs_def as f32 * self.ae_gain).round() as i32;
                s.write_ctrl_readback(CID_EXPOSURE_ABS, est_exp);
            }
            if self.ctrls.focus_auto {
                let stepped = ((self.af_pos / 5.0).round() * 5.0) as i32;
                s.write_ctrl_readback(CID_FOCUS_ABS, stepped);
            }
            if self.ctrls.wb_auto {
                let est_k = (self.spec.awb_ref_temp_k
                    * (self.awb_r / self.awb_b.max(0.2)).powf(0.65))
                .round() as i32;
                let snapped_k = (est_k / 10) * 10;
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
        let tilt_vel_px = (tilt_norm - self.prev_tilt_norm) * (src_h as f32 * 0.08);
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
        let zoom = (self.ctrls.zoom_abs as f32 / 100.0).clamp(1.0, 5.0);
        let h_mat = self.compute_3d_homography(t, out_w, out_h, zoom, pan_norm, tilt_norm);

        // 8. Requirement 6: Focus breathing + occasional refocus event every 6-12s
        let focus_breath = self.noise.sample_fbm2(t, 7.6, 501) * 9.0; // continuous subtle breathing
        let refocus_offset = self.step_refocus_event(dt);
        let base_focus = if self.ctrls.focus_auto {
            self.af_pos
        } else {
            self.ctrls.focus_abs as f32
        };
        let effective_focus = (base_focus + focus_breath + refocus_offset).clamp(0.0, 250.0);
        let focus_err = (effective_focus - self.spec.af_optimal_focus as f32).abs();
        let af_blur_weight = (focus_err / 90.0).clamp(0.0, 0.96);
        let af_blur_radius = (2 + (focus_err / 20.0).round() as usize).clamp(2, 10);

        // Sharpness: default 160 -> exact 0.40 post-grain USM amount (radius 1.0),
        // while keeping UVC sharpness slider (0..255) smoothly responsive across the full range.
        let sharp_delta = (self.ctrls.sharpness - self.ctrls.sharpness_def) as f32
            / (self.ctrls.sharpness_range as f32 * 0.5);
        let sharpness_gain = (0.40 + sharp_delta * 0.65).clamp(-0.35, 1.15);

        // 9. Requirement 4: Non-periodic luminance drift (3-7s wobble, 2-4 levels + slow random walk)
        let n_walk = next_normal(&mut self.rng_state);
        self.luma_walk += (-self.luma_walk / 11.0) * dt + 0.55 * sdt * n_walk;
        self.luma_walk = self.luma_walk.clamp(-1.8, 1.8);
        let wobble_levels = 2.1 * self.noise.sample(t, 4.37, 601)
            + 1.3 * self.noise.sample(t, 6.13, 602); // non-integer 3-7s cycles, ~2-4 levels
        let drift_levels = (wobble_levels + self.luma_walk).clamp(-4.2, 4.2);
        // Convert level shift (~2-4 / 255) into gentle multiplicative exposure gain wobble
        let drift_gain = (1.0 + drift_levels / 128.0).clamp(0.95, 1.05);

        // 10. Requirement 7: Exposure & White Balance (manual default + deliberate internal variation;
        //     continuous mode still works cleanly when requested)
        let gain_mult =
            0.65 + 0.70 * (self.ctrls.gain as f32 / self.ctrls.gain_def as f32).clamp(0.1, 3.0);
        let blc_mult = if self.ctrls.backlight_comp > 0 { 1.28 } else { 1.0 };
        let exp_mult = if self.ctrls.exposure_auto == 1 {
            let ratio =
                (self.ctrls.exposure_abs as f32 / self.ctrls.exposure_abs_def as f32).clamp(0.05, 8.0);
            ratio.powf(0.58) * gain_mult * blc_mult * drift_gain
        } else {
            self.ae_gain * (0.85 + 0.15 * gain_mult) * drift_gain
        };

        let (wb_r, wb_g, wb_b) = if self.ctrls.wb_auto {
            (self.awb_r, 1.0f32, self.awb_b)
        } else {
            // Subtle non-periodic illuminant warmth breathing (±55K over 13.7s) in manual mode
            let wb_drift_k = self.noise.sample_fbm2(t, 13.7, 701) * 55.0;
            kelvin_to_wb_gains(
                (self.ctrls.wb_temp as f32 + wb_drift_k).clamp(2000.0, 6500.0),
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
            .clamp(0.0, 2.5);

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

        // 12. Noise: Per-frame randomized Gaussian luma grain sigma in [1.0, 1.8]
        //     plus chroma noise at 25% of luma strength (targeting 2.0-3.0 mean luma delta, ±1.0 spread).
        let u_frame = next_unit(&mut self.rng_state);
        let env = 0.5 + 0.5 * self.noise.sample(t, 5.1, 801);
        let grain_sigma_luma = (1.02 + 0.62 * u_frame + 0.16 * env).clamp(1.0, 1.8);
        let grain_sigma_chroma = grain_sigma_luma * 0.25;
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

    fn compute_3d_homography(
        &self,
        t: f64,
        out_w: u32,
        out_h: u32,
        zoom: f32,
        pan_norm: f32,
        tilt_norm: f32,
    ) -> [f32; 9] {
        let ow = out_w.max(1) as f32;
        let oh = out_h.max(1) as f32;
        let aspect = ow / oh;

        // Overscan keeps every warped corner safely inside the >=2080x1170 source canvas
        let effective_overscan = self.overscan_margin.max(0.085).clamp(0.05, 0.25);
        let base_crop = (1.0 - effective_overscan) / zoom;
        let max_ptz_shift = (1.0 - base_crop).max(0.04);
        let ptz_x = pan_norm.clamp(-1.0, 1.0) * max_ptz_shift;
        let ptz_y = tilt_norm.clamp(-1.0, 1.0) * max_ptz_shift;

        // Smooth non-periodic 3D drift (halved speed: cycles strictly in 20-40s, zero sine!)
        let rot_deg = 1.5 * self.noise.sample_fbm2(t, 27.4, 101);
        let theta = rot_deg.to_radians();
        let cos_t = theta.cos();
        let sin_t = theta.sin();

        let tx_px = 4.0 * self.noise.sample_fbm2(t, 22.6, 102) + self.jitter_x;
        let ty_px = 4.0 * self.noise.sample_fbm2(t, 31.8, 103) + self.jitter_y;
        // Convert pixel translation into [-1, +1] normalized coordinates (2.0 / width)
        let tx_norm = (tx_px * 2.0) / ow;
        let ty_norm = (ty_px * 2.0) / oh;

        // Independent perspective shift on each of the 4 corners (cycles 20.8s..38.2s)
        let corner_cycles_x = [20.8, 33.4, 24.2, 36.8];
        let corner_cycles_y = [21.4, 28.6, 35.2, 38.2];
        let corner_amp_x = (11.0 * 2.0) / ow; // ±11px independent horizontal corner perspective
        let corner_amp_y = (8.0 * 2.0) / oh;  // ±8px independent vertical corner perspective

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

            let sx = (rx * base_crop + ptz_x + tx_norm + cx_shift).clamp(-0.996, 0.996);
            let sy = (ry * base_crop + ptz_y + ty_norm + cy_shift).clamp(-0.996, 0.996);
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

    fn step_ae(&mut self, mean_luma: f32, dt: f32) {
        let blc_boost = if self.ctrls.backlight_comp > 0 { 1.32 } else { 1.0 };
        self.ae_target_gain =
            ((self.spec.ae_target_luma * blc_boost) / mean_luma.max(0.06)).clamp(0.35, 3.2);

        if self.ctrls.exposure_auto != 3 {
            self.ae_phase = HuntPhase::Settled;
            return;
        }
        let err = self.ae_target_gain - self.ae_gain;
        let kp = 26.0;
        let kd = 6.2;
        let acc = kp * err - kd * self.ae_velocity;
        self.ae_velocity += acc * dt;
        self.ae_gain = (self.ae_gain + self.ae_velocity * dt).clamp(0.25, 3.8);
        self.ae_hunt_frames = self.ae_hunt_frames.saturating_add(1);

        if err.abs() < 0.015 && self.ae_velocity.abs() < 0.04 {
            self.ae_phase = HuntPhase::Settled;
        } else if self.ae_hunt_frames > 6 {
            self.ae_phase = HuntPhase::Settling;
        }
    }

    fn step_af(&mut self, dt: f32) {
        if !self.ctrls.focus_auto || self.af_phase == HuntPhase::Settled {
            return;
        }
        let idx = (self.af_hunt_step as usize).min(self.af_waypoints.len() - 1);
        let wp = self.af_waypoints[idx];
        let diff = wp - self.af_pos;
        let max_step = 260.0 * dt;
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

    fn step_awb(&mut self, rg: f32, bg: f32, dt: f32) {
        self.awb_target_r = (1.0 / rg.max(0.45)).clamp(0.68, 1.48);
        self.awb_target_b = (1.0 / bg.max(0.45)).clamp(0.68, 1.48);
        if !self.ctrls.wb_auto {
            self.awb_phase = HuntPhase::Settled;
            return;
        }
        let er = self.awb_target_r - self.awb_r;
        let eb = self.awb_target_b - self.awb_b;
        let kp = 18.0;
        let kd = 5.4;
        self.awb_vr += (kp * er - kd * self.awb_vr) * dt;
        self.awb_vb += (kp * eb - kd * self.awb_vb) * dt;
        self.awb_r = (self.awb_r + self.awb_vr * dt).clamp(0.60, 1.55);
        self.awb_b = (self.awb_b + self.awb_vb * dt).clamp(0.60, 1.55);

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

fn planckian_rgb(kelvin: f32) -> (f32, f32, f32) {
    let t = (kelvin.clamp(1500.0, 12000.0)) / 100.0;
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
        0.0
    } else {
        ((138.51773 * (t - 10.0).ln() - 305.0448) / 255.0).clamp(0.0, 1.0)
    };
    (1.0 / b.max(0.25), 1.0 / g.max(0.25), 1.0 / r.max(0.25))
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn three_a_state_machines_hunt_on_scene_change_and_settle() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        let mut tm = TemporalModel::new(&prof);

        // Verify Requirement 7: defaults are "manual"
        assert_eq!(tm.ctrls.exposure_auto, 1);
        assert!(!tm.ctrls.wb_auto);
        assert!(!tm.ctrls.focus_auto);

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
            } else if (opt.h_mat[6] - h_first[6]).abs() > 1e-4
                || (opt.h_mat[7] - h_first[7]).abs() > 1e-4
            {
                h_moved = true;
            }
            assert!(
                (1.0..=1.8).contains(&opt.grain_sigma_luma),
                "grain sigma out of [1.0,1.8]: {}",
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
}
