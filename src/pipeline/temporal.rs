//! Stage 4: Temporal Model & Live V4L2 Control Application
//! - Motion-proportional rolling-shutter scanline skew
//! - Smoothed Ornstein-Uhlenbeck handheld micro-jitter walk
//! - Auto-Exposure (AE), Auto-Focus (AF), and Auto-White-Balance (AWB) state machines
//!   that visibly hunt on scene/illuminant changes and settle afterwards
//! - Live V4L2 control mapping (every control drives a visible pipeline parameter)

use crate::pipeline::optics::OpticsParams;
use crate::profile::{DeviceProfile, TemporalSpec};
use crate::shm::ShmHandle;
use rand::RngCore;
use rayon::prelude::*;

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
    pub exposure_auto: i32, // 1 = Manual, 3 = Aperture Priority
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
        let (wba_d, _, _) = get("white_balance_automatic", 1, 0, 1);
        let (wbt_d, _, _) = get("white_balance_temperature", 4000, 2000, 6500);
        let (ea_d, _, _) = get("auto_exposure", 3, 0, 3);
        let (ex_d, _, _) = get("exposure_time_absolute", 250, 3, 2047);
        let (ed_d, _, _) = get("exposure_dynamic_framerate", 1, 0, 1);
        let (pn_d, _, pn_mx) = get("pan_absolute", 0, -36000, 36000);
        let (tl_d, _, tl_mx) = get("tilt_absolute", 0, -36000, 36000);
        let (fa_d, _, _) = get("focus_automatic_continuous", 1, 0, 1);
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

pub struct TemporalModel {
    pub spec: TemporalSpec,
    pub ctrls: ControlValues,

    // Smoothed handheld micro-jitter (2D damped Ornstein-Uhlenbeck walk)
    pub jitter_x: f32,
    pub jitter_y: f32,
    jitter_vx: f32,
    jitter_vy: f32,
    rng_state: u64,

    // Scene motion estimation via 1D downsampled luma projections
    prev_proj_x: Vec<f32>,
    prev_proj_y: Vec<f32>,
    prev_pan_norm: f32,
    prev_tilt_norm: f32,
    pub rs_dx: Vec<f32>,
    pub rs_dy: Vec<f32>,

    // Scene-change tracking
    prev_luma: f32,
    prev_rg: f32,
    prev_bg: f32,
    initialized: bool,

    // AE state machine
    pub ae_phase: HuntPhase,
    pub ae_gain: f32,
    ae_velocity: f32,
    ae_target_gain: f32,
    ae_hunt_frames: u32,

    // AF state machine (contrast-detection hill-climbing sweep)
    pub af_phase: HuntPhase,
    pub af_pos: f32,
    af_hunt_step: u32,
    af_waypoints: [f32; 5],

    // AWB state machine
    pub awb_phase: HuntPhase,
    pub awb_r: f32,
    pub awb_b: f32,
    awb_vr: f32,
    awb_vb: f32,
    awb_target_r: f32,
    awb_target_b: f32,

    // Wall clock for mains flicker phase
    elapsed_sec: f32,
}

impl TemporalModel {
    pub fn new(profile: &DeviceProfile) -> Self {
        let mut os_rng = rand::rngs::OsRng;
        let opt_focus = profile.temporal.af_optimal_focus as f32;
        Self {
            spec: profile.temporal.clone(),
            ctrls: ControlValues::from_profile(profile),
            jitter_x: 0.0,
            jitter_y: 0.0,
            jitter_vx: 0.0,
            jitter_vy: 0.0,
            rng_state: os_rng.next_u64() ^ 0x517C_C1B7_2722_0A95,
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
            ae_phase: HuntPhase::Hunting,
            ae_gain: 0.85,
            ae_velocity: 0.0,
            ae_target_gain: 1.0,
            ae_hunt_frames: 0,
            af_phase: if profile.temporal.af_hunt_amplitude > 0.0 {
                HuntPhase::Hunting
            } else {
                HuntPhase::Settled
            },
            af_pos: opt_focus + profile.temporal.af_hunt_amplitude * 0.5,
            af_hunt_step: 0,
            af_waypoints: [
                opt_focus + profile.temporal.af_hunt_amplitude,
                opt_focus - profile.temporal.af_hunt_amplitude * 0.45,
                opt_focus + profile.temporal.af_hunt_amplitude * 0.16,
                opt_focus - profile.temporal.af_hunt_amplitude * 0.05,
                opt_focus,
            ],
            awb_phase: HuntPhase::Hunting,
            awb_r: 1.06,
            awb_b: 0.94,
            awb_vr: 0.0,
            awb_vb: 0.0,
            awb_target_r: 1.0,
            awb_target_b: 1.0,
            elapsed_sec: 0.0,
        }
    }

    pub fn notify_source_changed(&mut self) {
        // Re-trigger 3A adaptation cleanly on the newly loaded image/video source
        self.initialized = false;
    }

    pub fn manual_iso_multiplier(&self) -> f32 {
        let gain_ratio = (self.ctrls.gain as f32 / self.ctrls.gain_def as f32).clamp(0.25, 4.0);
        if self.ctrls.exposure_auto == 1 {
            // Manual exposure: manual gain directly drives simulated ISO & noise
            gain_ratio
        } else {
            // Auto exposure: gain trim + AE gain modulate ISO
            (self.ae_gain * (0.7 + 0.3 * gain_ratio)).clamp(0.5, 4.0)
        }
    }

    pub fn low_light_fps_scale(&self) -> f32 {
        if self.ctrls.exposure_dyn_fps && self.prev_luma < 0.08 {
            0.75
        } else {
            1.0
        }
    }

    /// Updates motion estimation, handheld micro-jitter, rolling-shutter scanline table,
    /// and AE/AF/AWB state machines; returns optical parameters for Stage 3.
    pub fn step(
        &mut self,
        src_rgb: &[u8],
        src_w: u32,
        src_h: u32,
        out_h: u32,
        dt: f32,
        shm: Option<&ShmHandle>,
    ) -> OpticsParams {
        let dt = dt.clamp(0.005, 0.15);
        self.elapsed_sec += dt;

        // 1. Sync live controls from SHM
        if let Some(s) = shm {
            self.ctrls.sync_from_shm(s);
        }

        // 2. Measure downsampled scene statistics (64x36 grid)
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

        // 3. Detect scene/illuminant changes to trigger AE/AF/AWB hunting
        if !self.initialized {
            self.initialized = true;
            self.prev_luma = mean_luma;
            self.prev_rg = rg;
            self.prev_bg = bg;
            self.trigger_hunt(mean_luma, rg, bg);
        } else {
            let dl = (mean_luma - self.prev_luma).abs();
            let dc = (rg - self.prev_rg).abs().max((bg - self.prev_bg).abs());
            if dl > self.spec.scene_change_luma_thresh || dc > self.spec.scene_change_chroma_thresh {
                self.trigger_hunt(mean_luma, rg, bg);
            }
            // Slow exponential baseline update
            self.prev_luma += (mean_luma - self.prev_luma) * 0.25;
            self.prev_rg += (rg - self.prev_rg) * 0.25;
            self.prev_bg += (bg - self.prev_bg) * 0.25;
        }

        // 4. Advance AE, AF, AWB state machines
        self.step_ae(mean_luma, dt);
        self.step_af(dt);
        self.step_awb(rg, bg, dt);

        // Update readback controls in SHM only when auto-mode owns them (so manual overrides stick!)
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
                let est_k = (self.spec.awb_ref_temp_k * (self.awb_r / self.awb_b.max(0.2)).powf(0.65))
                    .round() as i32;
                let snapped_k = (est_k / 10) * 10;
                s.write_ctrl_readback(CID_WB_TEMP, snapped_k);
            }
        }

        // 5. Evolve damped 2D Ornstein-Uhlenbeck handheld micro-jitter walk
        let nx = next_normal(&mut self.rng_state);
        let ny = next_normal(&mut self.rng_state);
        let sdt = dt.sqrt();
        let ax = -self.spec.jitter_stiffness * self.jitter_x - self.spec.jitter_damping * self.jitter_vx;
        let ay = -self.spec.jitter_stiffness * self.jitter_y - self.spec.jitter_damping * self.jitter_vy;
        self.jitter_vx += ax * dt + self.spec.jitter_sigma * sdt * nx;
        self.jitter_vy += ay * dt + self.spec.jitter_sigma * sdt * ny;
        self.jitter_x = (self.jitter_x + self.jitter_vx * dt).clamp(-4.0, 4.0);
        self.jitter_y = (self.jitter_y + self.jitter_vy * dt).clamp(-4.0, 4.0);

        // 6. Compute per-scanline rolling-shutter skew proportional to total motion
        let pan_norm = (self.ctrls.pan_abs as f32 / self.ctrls.pan_max as f32).clamp(-1.0, 1.0);
        let tilt_norm = (self.ctrls.tilt_abs as f32 / self.ctrls.tilt_max as f32).clamp(-1.0, 1.0);
        let pan_vel_px = (pan_norm - self.prev_pan_norm) * (src_w as f32 * 0.08);
        let tilt_vel_px = (tilt_norm - self.prev_tilt_norm) * (src_h as f32 * 0.08);
        self.prev_pan_norm = pan_norm;
        self.prev_tilt_norm = tilt_norm;

        let total_vx = (vx_scene + self.jitter_vx * dt + pan_vel_px) * self.spec.rolling_shutter_gain;
        let total_vy = (vy_scene + self.jitter_vy * dt + tilt_vel_px) * self.spec.rolling_shutter_gain;
        let readout = self.spec.rolling_shutter_readout;

        if self.rs_dx.len() != out_h as usize {
            self.rs_dx.resize(out_h as usize, 0.0);
            self.rs_dy.resize(out_h as usize, 0.0);
        }
        let inv_h = 1.0 / (out_h.max(1) as f32);
        for y in 0..out_h as usize {
            let row_phase = (y as f32 * inv_h) - 0.5;
            self.rs_dx[y] = (-total_vx * readout * row_phase).clamp(-18.0, 18.0);
            self.rs_dy[y] = (-total_vy * readout * row_phase).clamp(-14.0, 14.0);
        }

        // 7. Compute focus blur & sharpness params for Stage 3
        let active_focus = if self.ctrls.focus_auto {
            self.af_pos
        } else {
            self.ctrls.focus_abs as f32
        };
        let focus_err = (active_focus - self.spec.af_optimal_focus as f32).abs();
        let af_blur_weight = (focus_err / 90.0).clamp(0.0, 0.96);
        let af_blur_radius = (2 + (focus_err / 20.0).round() as usize).clamp(2, 10);

        let sharp_norm =
            (self.ctrls.sharpness - self.ctrls.sharpness_def) as f32 / (self.ctrls.sharpness_range as f32 * 0.5);
        let sharpness_gain = (sharp_norm * 0.95).clamp(-0.65, 1.15);

        OpticsParams {
            zoom: (self.ctrls.zoom_abs as f32 / 100.0).clamp(1.0, 5.0),
            pan_norm,
            tilt_norm,
            jitter_x_px: self.jitter_x,
            jitter_y_px: self.jitter_y,
            af_blur_weight,
            af_blur_radius,
            sharpness_gain,
        }
    }

    fn trigger_hunt(&mut self, mean_luma: f32, rg: f32, bg: f32) {
        let blc_boost = if self.ctrls.backlight_comp > 0 { 1.32 } else { 1.0 };
        self.ae_target_gain =
            ((self.spec.ae_target_luma * blc_boost) / mean_luma.max(0.06)).clamp(0.35, 3.2);
        self.ae_phase = HuntPhase::Hunting;
        self.ae_hunt_frames = 0;
        // Inject realistic initial overshoot impulse
        let dir = if self.ae_target_gain >= self.ae_gain { 1.0 } else { -1.0 };
        self.ae_velocity += dir * self.spec.ae_overshoot * 3.5;

        if self.spec.af_hunt_amplitude > 0.0 {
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

        // Gray-world illuminant correction target
        self.awb_target_r = (1.0 / rg.max(0.45)).clamp(0.68, 1.48);
        self.awb_target_b = (1.0 / bg.max(0.45)).clamp(0.68, 1.48);
        self.awb_phase = HuntPhase::Hunting;
        self.awb_vr += (self.awb_target_r - self.awb_r) * 2.2;
        self.awb_vb += (self.awb_target_b - self.awb_b) * 2.2;
    }

    fn step_ae(&mut self, mean_luma: f32, dt: f32) {
        let blc_boost = if self.ctrls.backlight_comp > 0 { 1.32 } else { 1.0 };
        self.ae_target_gain =
            ((self.spec.ae_target_luma * blc_boost) / mean_luma.max(0.06)).clamp(0.35, 3.2);

        if self.ctrls.exposure_auto != 3 {
            self.ae_phase = HuntPhase::Settled;
            return;
        }
        // Underdamped 2nd-order controller: visibly overshoots then settles smoothly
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

        if er.abs() < 0.01 && eb.abs() < 0.01 && self.awb_vr.abs() < 0.03 && self.awb_vb.abs() < 0.03 {
            self.awb_phase = HuntPhase::Settled;
        } else if er.abs() < 0.04 && eb.abs() < 0.04 {
            self.awb_phase = HuntPhase::Settling;
        }
    }

    /// Applies exposure, white balance, power-line flicker, brightness, contrast,
    /// and saturation to `opt_f32` (`out_w x out_h`), outputting `u8` RGB24 (`out_rgb`).
    pub fn apply_isp_to_rgb24(
        &self,
        opt_f32: &[f32],
        out_w: u32,
        out_h: u32,
        out_rgb: &mut Vec<u8>,
    ) {
        let w = out_w as usize;
        let h = out_h as usize;
        let needed = w * h * 3;
        if out_rgb.len() != needed {
            out_rgb.resize(needed, 0);
        }

        // Exposure multiplier
        let gain_mult = 0.65 + 0.70 * (self.ctrls.gain as f32 / self.ctrls.gain_def as f32).clamp(0.1, 3.0);
        let blc_mult = if self.ctrls.backlight_comp > 0 { 1.28 } else { 1.0 };
        let exp_mult = if self.ctrls.exposure_auto == 1 {
            let ratio = (self.ctrls.exposure_abs as f32 / self.ctrls.exposure_abs_def as f32).clamp(0.05, 8.0);
            ratio.powf(0.58) * gain_mult * blc_mult
        } else {
            self.ae_gain * (0.85 + 0.15 * gain_mult)
        };

        // White balance channel gains
        let (wb_r, wb_g, wb_b) = if self.ctrls.wb_auto {
            (self.awb_r, 1.0f32, self.awb_b)
        } else {
            kelvin_to_wb_gains(self.ctrls.wb_temp as f32, self.spec.awb_ref_temp_k)
        };

        // Brightness, contrast, saturation
        let bright_off = ((self.ctrls.brightness - self.ctrls.brightness_def) as f32
            / (self.ctrls.brightness_range as f32 * 0.5))
            * 0.36;
        let contrast_exp = (self.ctrls.contrast - self.ctrls.contrast_def) as f32
            / (self.ctrls.contrast_range as f32 * 0.35);
        let contrast_mult = 2.0f32.powf(contrast_exp.clamp(-1.8, 1.8));
        let sat_mult = (self.ctrls.saturation as f32 / self.ctrls.saturation_def.max(1) as f32)
            .clamp(0.0, 2.5);

        // Power line frequency: 0 = disabled (subtle rolling 100Hz mains ripple),
        // 1 = 50 Hz filter (very subtle beat at 60Hz light), 2 = 60 Hz clean.
        let (flicker_amp, flicker_cycles, flicker_phase) = match self.ctrls.power_line_freq {
            0 => (0.045f32, 2.4f32, self.elapsed_sec * 18.0),
            1 => (0.022f32, 1.6f32, self.elapsed_sec * 10.0),
            _ => (0.0f32, 1.0f32, 0.0f32),
        };

        let r_scale = exp_mult * wb_r;
        let g_scale = exp_mult * wb_g;
        let b_scale = exp_mult * wb_b;
        let inv_h = 1.0 / (h.max(1) as f32);

        out_rgb
            .par_chunks_mut(w * 3)
            .enumerate()
            .for_each(|(y, dst_row)| {
                let src_row = &opt_f32[y * w * 3..(y + 1) * w * 3];
                let row_flicker = if flicker_amp > 0.0 {
                    1.0 + flicker_amp
                        * (2.0 * std::f32::consts::PI * flicker_cycles * (y as f32 * inv_h)
                            + flicker_phase)
                            .sin()
                } else {
                    1.0
                };
                let rs = r_scale * row_flicker;
                let gs = g_scale * row_flicker;
                let bs = b_scale * row_flicker;

                for x in 0..w {
                    let i = x * 3;
                    let mut r = src_row[i] * rs;
                    let mut g = src_row[i + 1] * gs;
                    let mut b = src_row[i + 2] * bs;

                    // Soft shoulder highlight rolloff (like CMOS ISP tone curve)
                    r = soft_clip(r);
                    g = soft_clip(g);
                    b = soft_clip(b);

                    // Contrast around 0.5 + brightness offset
                    r = (r - 0.5) * contrast_mult + 0.5 + bright_off;
                    g = (g - 0.5) * contrast_mult + 0.5 + bright_off;
                    b = (b - 0.5) * contrast_mult + 0.5 + bright_off;

                    // Saturation around BT.601 luma
                    let luma = 0.299 * r + 0.587 * g + 0.114 * b;
                    r = luma + (r - luma) * sat_mult;
                    g = luma + (g - luma) * sat_mult;
                    b = luma + (b - luma) * sat_mult;

                    dst_row[i] = (r.clamp(0.0, 1.0) * 255.0 + 0.5) as u8;
                    dst_row[i + 1] = (g.clamp(0.0, 1.0) * 255.0 + 0.5) as u8;
                    dst_row[i + 2] = (b.clamp(0.0, 1.0) * 255.0 + 0.5) as u8;
                }
            });
    }
}

#[inline]
fn soft_clip(v: f32) -> f32 {
    if v <= 0.85 {
        v.max(0.0)
    } else {
        0.85 + 0.15 * ((v - 0.85) / (0.15 + (v - 0.85)))
    }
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
    // Invert relative to illuminant so higher WB K warms the image cleanly like UVC webcams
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
fn next_normal(state: &mut u64) -> f32 {
    let mut x = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= x >> 31;
    *state = x;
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
        let dark = vec![40u8; 320 * 240 * 3];
        let bright = vec![200u8; 320 * 240 * 3];

        // Settle on dark scene
        for _ in 0..90 {
            tm.step(&dark, 320, 240, 240, 1.0 / 30.0, None);
        }
        assert_eq!(tm.ae_phase, HuntPhase::Settled);
        assert_eq!(tm.af_phase, HuntPhase::Settled);
        assert_eq!(tm.awb_phase, HuntPhase::Settled);

        // Sudden scene cut to bright scene must trigger hunting!
        tm.step(&bright, 320, 240, 240, 1.0 / 30.0, None);
        assert_ne!(tm.ae_phase, HuntPhase::Settled);
        assert_ne!(tm.af_phase, HuntPhase::Settled);

        // And must settle again within ~3 seconds
        let mut saw_defocus = false;
        for _ in 0..90 {
            let opt = tm.step(&bright, 320, 240, 240, 1.0 / 30.0, None);
            if opt.af_blur_weight > 0.15 {
                saw_defocus = true;
            }
        }
        assert!(saw_defocus, "AF should visibly hunt through defocus on scene cut");
        assert_eq!(tm.ae_phase, HuntPhase::Settled);
        assert_eq!(tm.af_phase, HuntPhase::Settled);
    }
}
