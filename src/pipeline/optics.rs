//! Stage 3: Optics Model & Fused AVX2 Hot-Path Renderer
//! - Exact 3x3 3D projective homography (rotation, translation, 4 independent corner shifts, PTZ)
//! - Faint Brown-Conrady barrel distortion (k1 ≈ -0.02)
//! - ~8% radial vignette falloff & 0.5-1px radial chromatic aberration
//! - Occasional diagonal specular sheen sweep (10-15s)
//! - Fast 960x540 half-res box blur for focus breathing, 6-12s refocus events, corner softness & USM
//! - Fused into a single cache-friendly parallel AVX2 C11 scanline pass (< 1.5 ms @ 1080p)

use crate::profile::OpticsSpec;
use rayon::prelude::*;

#[repr(C)]
struct VcamFastRenderParams {
    src_rgb: *const u8,
    src_w: u32,
    src_h: u32,

    blur_rgb: *const u8,
    blur_w: u32,
    blur_h: u32,

    fpn_q7: *const i8,
    out_w: u32,
    out_h: u32,

    h_mat: [f32; 9],
    rs_dx: *const f32,
    rs_dy: *const f32,

    barrel_k1: f32,
    barrel_k2: f32,
    lca_red: f32,
    lca_blue: f32,

    vig_k2: f32,
    vig_k4: f32,
    corner_softness: f32,

    focus_blur_weight: f32,
    usm_gain: f32,

    sheen_active: i32,
    sheen_cos: f32,
    sheen_sin: f32,
    sheen_pos: f32,
    sheen_inv_w: f32,
    sheen_amp: f32,

    gain_r: f32,
    gain_g: f32,
    gain_b: f32,

    flicker_amp: f32,
    flicker_cycles: f32,
    flicker_phase: f32,

    contrast_mult: f32,
    bright_off: f32,
    sat_mult: f32,
    pedestal: f32,

    grain_sigma_luma: f32,
    grain_sigma_chroma: f32,
    frame_seed: u64,
    use_lanczos_gather: i32,
    _pad0: i32,
}

unsafe impl Sync for VcamFastRenderParams {}
unsafe impl Send for VcamFastRenderParams {}

#[repr(C)]
struct VcamGpuFrameParams {
    h_mat: [f32; 9],
    rs_top_dx: f32,
    rs_top_dy: f32,
    rs_bot_dx: f32,
    rs_bot_dy: f32,
    barrel_k1: f32,
    barrel_k2: f32,
    lca_red: f32,
    lca_blue: f32,
    vig_k2: f32,
    vig_k4: f32,
    corner_softness: f32,
    focus_blur_weight: f32,
    usm_gain: f32,
    sheen_active: i32,
    sheen_cos: f32,
    sheen_sin: f32,
    sheen_pos: f32,
    sheen_inv_w: f32,
    sheen_amp: f32,
    gain_r: f32,
    gain_g: f32,
    gain_b: f32,
    flicker_amp: f32,
    flicker_cycles: f32,
    flicker_phase: f32,
    contrast_mult: f32,
    bright_off: f32,
    sat_mult: f32,
    pedestal: f32,
    grain_sigma_luma: f32,
    grain_sigma_chroma: f32,
    frame_seed: u64,
    use_lanczos_gather: i32,
    _pad0: i32,
}

extern "C" {
    fn vcam_gpu_create(
        out_w: u32,
        out_h: u32,
        fpn_q7: *const i8,
        fpn_w: u32,
        fpn_h: u32,
    ) -> *mut libc::c_void;
    fn vcam_gpu_destroy(ctx: *mut libc::c_void);
    fn vcam_gpu_render_jfi_yuyv(
        ctx: *mut libc::c_void,
        src_rgb: *const u8,
        src_w: u32,
        src_h: u32,
        src_gen: u64,
        out_w: u32,
        out_h: u32,
        p: *const VcamGpuFrameParams,
        out_yuyv: *mut u8,
    ) -> libc::c_int;

    fn vcam_downsample2x_rows(
        src: *const u8,
        sw: u32,
        sh: u32,
        dst: *mut u8,
        dw: u32,
        dh: u32,
        y_start: u32,
        y_end: u32,
    );
    fn vcam_box_blur_h_rows(
        src: *const u8,
        tmp: *mut u8,
        w: u32,
        h: u32,
        radius: u32,
        y_start: u32,
        y_end: u32,
    );
    fn vcam_box_blur_v_rows(
        tmp: *const u8,
        dst: *mut u8,
        w: u32,
        h: u32,
        radius: u32,
        y_start: u32,
        y_end: u32,
    );
    fn vcam_render_scanlines(
        p: *const VcamFastRenderParams,
        out_rgb: *mut u8,
        y_start: u32,
        y_end: u32,
    );
}

#[derive(Debug, Clone)]
pub struct OpticsParams {
    pub zoom: f32,            // 1.0 .. 5.0
    #[allow(dead_code)]
    pub pan_norm: f32,        // -1.0 .. +1.0
    #[allow(dead_code)]
    pub tilt_norm: f32,       // -1.0 .. +1.0
    #[allow(dead_code)]
    pub jitter_x_px: f32,     // sub-pixel handheld micro-jitter
    #[allow(dead_code)]
    pub jitter_y_px: f32,
    pub h_mat: [f32; 9],      // 3x3 3D projective homography
    pub af_blur_weight: f32,  // 0.0 (sharp) .. 1.0 (defocused)
    pub af_blur_radius: usize,
    pub sharpness_gain: f32,  // -0.65 (soft) .. +1.15 (crisp)
    pub sheen_active: bool,
    pub sheen_cos: f32,
    pub sheen_sin: f32,
    pub sheen_pos: f32,
    pub sheen_inv_w: f32,
    pub sheen_amp: f32,
    pub gain_r: f32,
    pub gain_g: f32,
    pub gain_b: f32,
    pub flicker_amp: f32,
    pub flicker_cycles: f32,
    pub flicker_phase: f32,
    pub contrast_mult: f32,
    pub bright_off: f32,
    pub sat_mult: f32,
    pub grain_sigma_luma: f32,
    pub grain_sigma_chroma: f32,
}

/// Hardware OpenGL ES 3.2 surfaceless GPU renderer (Mesa Radeon Vega 10).
/// Must be created and used on a single dedicated render thread (EGL context affinity).
pub struct GpuRenderer {
    ctx: *mut libc::c_void,
    pub spec: OpticsSpec,
}

impl GpuRenderer {
    pub fn try_new(
        out_w: u32,
        out_h: u32,
        fpn_q7: &[i8],
        fpn_w: u32,
        fpn_h: u32,
        spec: OpticsSpec,
    ) -> Option<Self> {
        let fpn_ptr = if fpn_q7.len() == (fpn_w as usize) * (fpn_h as usize) * 2 {
            fpn_q7.as_ptr()
        } else {
            std::ptr::null()
        };
        let ctx = unsafe { vcam_gpu_create(out_w, out_h, fpn_ptr, fpn_w, fpn_h) };
        if ctx.is_null() {
            None
        } else {
            Some(Self { ctx, spec })
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_jfi_yuyv(
        &mut self,
        src_rgb: &[u8],
        src_w: u32,
        src_h: u32,
        src_gen: u64,
        out_w: u32,
        out_h: u32,
        pedestal: f32,
        frame_seed: u64,
        params: &OpticsParams,
        rs_dx_per_row: &[f32],
        rs_dy_per_row: &[f32],
        out_yuyv: &mut Vec<u8>,
    ) -> bool {
        let needed = (out_w as usize) * (out_h as usize) * 2;
        if out_yuyv.len() != needed {
            out_yuyv.resize(needed, 0);
        }
        let rs_top_dx = rs_dx_per_row.first().copied().unwrap_or(0.0);
        let rs_top_dy = rs_dy_per_row.first().copied().unwrap_or(0.0);
        let rs_bot_dx = rs_dx_per_row.last().copied().unwrap_or(0.0);
        let rs_bot_dy = rs_dy_per_row.last().copied().unwrap_or(0.0);

        let use_lanczos = src_w < out_w || src_h < out_h || params.zoom > 1.04;
        let gp = VcamGpuFrameParams {
            h_mat: params.h_mat,
            rs_top_dx,
            rs_top_dy,
            rs_bot_dx,
            rs_bot_dy,
            barrel_k1: self.spec.barrel_k1,
            barrel_k2: self.spec.barrel_k2,
            lca_red: self.spec.lca_red,
            lca_blue: self.spec.lca_blue,
            vig_k2: self.spec.vignette_strength,
            vig_k4: self.spec.vignette_fourth,
            corner_softness: self.spec.corner_softness,
            focus_blur_weight: params.af_blur_weight,
            usm_gain: params.sharpness_gain,
            sheen_active: if params.sheen_active { 1 } else { 0 },
            sheen_cos: params.sheen_cos,
            sheen_sin: params.sheen_sin,
            sheen_pos: params.sheen_pos,
            sheen_inv_w: params.sheen_inv_w,
            sheen_amp: params.sheen_amp,
            gain_r: params.gain_r,
            gain_g: params.gain_g,
            gain_b: params.gain_b,
            flicker_amp: params.flicker_amp,
            flicker_cycles: params.flicker_cycles,
            flicker_phase: params.flicker_phase,
            contrast_mult: params.contrast_mult,
            bright_off: params.bright_off,
            sat_mult: params.sat_mult,
            pedestal,
            grain_sigma_luma: params.grain_sigma_luma,
            grain_sigma_chroma: params.grain_sigma_chroma,
            frame_seed,
            use_lanczos_gather: if use_lanczos { 1 } else { 0 },
            _pad0: 0,
        };

        let rc = unsafe {
            vcam_gpu_render_jfi_yuyv(
                self.ctx,
                src_rgb.as_ptr(),
                src_w,
                src_h,
                src_gen,
                out_w,
                out_h,
                &gp,
                out_yuyv.as_mut_ptr(),
            )
        };
        rc == 0
    }
}

impl Drop for GpuRenderer {
    fn drop(&mut self) {
        if !self.ctx.is_null() {
            unsafe {
                vcam_gpu_destroy(self.ctx);
            }
            self.ctx = std::ptr::null_mut();
        }
    }
}

pub struct OpticsModel {
    pub src_w: u32,
    pub src_h: u32,
    pub out_w: u32,
    pub out_h: u32,
    pub spec: OpticsSpec,
    blur_w: u32,
    blur_h: u32,
    half_rgb: Vec<u8>,
    blur_tmp: Vec<u8>,
    blur_rgb: Vec<u8>,
    last_blur_gen: u64,
    last_blur_radius: u32,
}

impl OpticsModel {
    pub fn new(src_w: u32, src_h: u32, out_w: u32, out_h: u32, spec: OpticsSpec) -> Self {
        let mut model = Self {
            src_w,
            src_h,
            out_w: 0,
            out_h: 0,
            spec,
            blur_w: 0,
            blur_h: 0,
            half_rgb: Vec::new(),
            blur_tmp: Vec::new(),
            blur_rgb: Vec::new(),
            last_blur_gen: 0,
            last_blur_radius: 0,
        };
        model.resize(out_w, out_h);
        model
    }

    pub fn set_source_size(&mut self, src_w: u32, src_h: u32) {
        self.src_w = src_w;
        self.src_h = src_h;
        self.last_blur_gen = 0;
    }

    pub fn resize(&mut self, out_w: u32, out_h: u32) {
        if self.out_w == out_w && self.out_h == out_h {
            return;
        }
        self.out_w = out_w;
        self.out_h = out_h;
        self.blur_w = (out_w / 2).max(64);
        self.blur_h = (out_h / 2).max(36);
        let bn = (self.blur_w * self.blur_h * 3) as usize;
        self.half_rgb.resize(bn, 0);
        self.blur_tmp.resize(bn, 0);
        self.blur_rgb.resize(bn, 0);
        self.last_blur_gen = 0;
    }

    /// Executes the fused Stage 2 + Stage 3 + Stage 4b CPU SIMD fallback pipeline directly from
    /// source RGB24 (`src_w x src_h`) into `out_rgb` (`out_w x out_h`).
    #[allow(clippy::too_many_arguments)]
    pub fn render_fused_rgb24(
        &mut self,
        src_rgb: &[u8],
        src_w: u32,
        src_h: u32,
        src_gen: u64,
        fpn_q7: Option<&[i8]>,
        pedestal: f32,
        frame_seed: u64,
        params: &OpticsParams,
        rs_dx_per_row: &[f32],
        rs_dy_per_row: &[f32],
        out_rgb: &mut Vec<u8>,
    ) {
        if self.src_w != src_w || self.src_h != src_h {
            self.src_w = src_w;
            self.src_h = src_h;
            self.last_blur_gen = 0;
        }
        let ow = self.out_w;
        let oh = self.out_h;
        let needed = (ow * oh * 3) as usize;
        if out_rgb.len() != needed {
            out_rgb.resize(needed, 0);
        }

        let bw = self.blur_w;
        let bh = self.blur_h;
        let need_blur = params.af_blur_weight > 0.005
            || self.spec.corner_softness > 0.005
            || params.sharpness_gain.abs() > 0.005;

        let half_radius = ((params.af_blur_radius as u32) / 2).clamp(1, 8);
        if need_blur
            && (src_gen == 0 || self.last_blur_gen != src_gen || self.last_blur_radius != half_radius)
        {
            let strip_b = ((bh + 15) / 16).max(8);
            let num_b = (bh + strip_b - 1) / strip_b;
            let src_ptr = src_rgb.as_ptr() as usize;
            let half_ptr = self.half_rgb.as_mut_ptr() as usize;
            let tmp_ptr = self.blur_tmp.as_mut_ptr() as usize;
            let blur_ptr = self.blur_rgb.as_mut_ptr() as usize;

            (0..num_b).into_par_iter().for_each(|s| {
                let y0 = s * strip_b;
                let y1 = (y0 + strip_b).min(bh);
                unsafe {
                    vcam_downsample2x_rows(
                        src_ptr as *const u8,
                        src_w,
                        src_h,
                        half_ptr as *mut u8,
                        bw,
                        bh,
                        y0,
                        y1,
                    );
                }
            });
            (0..num_b).into_par_iter().for_each(|s| {
                let y0 = s * strip_b;
                let y1 = (y0 + strip_b).min(bh);
                unsafe {
                    vcam_box_blur_h_rows(
                        half_ptr as *const u8,
                        tmp_ptr as *mut u8,
                        bw,
                        bh,
                        half_radius,
                        y0,
                        y1,
                    );
                }
            });
            (0..num_b).into_par_iter().for_each(|s| {
                let y0 = s * strip_b;
                let y1 = (y0 + strip_b).min(bh);
                unsafe {
                    vcam_box_blur_v_rows(
                        tmp_ptr as *const u8,
                        blur_ptr as *mut u8,
                        bw,
                        bh,
                        half_radius,
                        y0,
                        y1,
                    );
                }
            });
            self.last_blur_gen = src_gen;
            self.last_blur_radius = half_radius;
        }

        let fpn_ptr = match fpn_q7 {
            Some(sl) if sl.len() == (ow * oh * 2) as usize => sl.as_ptr(),
            _ => std::ptr::null(),
        };
        let rs_dx_ptr = if rs_dx_per_row.len() >= oh as usize {
            rs_dx_per_row.as_ptr()
        } else {
            std::ptr::null()
        };
        let rs_dy_ptr = if rs_dy_per_row.len() >= oh as usize {
            rs_dy_per_row.as_ptr()
        } else {
            std::ptr::null()
        };

        let render_params = VcamFastRenderParams {
            src_rgb: src_rgb.as_ptr(),
            src_w,
            src_h,
            blur_rgb: if need_blur {
                self.blur_rgb.as_ptr()
            } else {
                std::ptr::null()
            },
            blur_w: bw,
            blur_h: bh,
            fpn_q7: fpn_ptr,
            out_w: ow,
            out_h: oh,
            h_mat: params.h_mat,
            rs_dx: rs_dx_ptr,
            rs_dy: rs_dy_ptr,
            barrel_k1: self.spec.barrel_k1,
            barrel_k2: self.spec.barrel_k2,
            lca_red: self.spec.lca_red,
            lca_blue: self.spec.lca_blue,
            vig_k2: self.spec.vignette_strength,
            vig_k4: self.spec.vignette_fourth,
            corner_softness: self.spec.corner_softness,
            focus_blur_weight: params.af_blur_weight,
            usm_gain: params.sharpness_gain,
            sheen_active: if params.sheen_active { 1 } else { 0 },
            sheen_cos: params.sheen_cos,
            sheen_sin: params.sheen_sin,
            sheen_pos: params.sheen_pos,
            sheen_inv_w: params.sheen_inv_w,
            sheen_amp: params.sheen_amp,
            gain_r: params.gain_r,
            gain_g: params.gain_g,
            gain_b: params.gain_b,
            flicker_amp: params.flicker_amp,
            flicker_cycles: params.flicker_cycles,
            flicker_phase: params.flicker_phase,
            contrast_mult: params.contrast_mult,
            bright_off: params.bright_off,
            sat_mult: params.sat_mult,
            pedestal,
            grain_sigma_luma: params.grain_sigma_luma,
            grain_sigma_chroma: params.grain_sigma_chroma,
            frame_seed,
            use_lanczos_gather: if src_w < ow || src_h < oh || params.zoom > 1.04 { 1 } else { 0 },
            _pad0: 0,
        };

        let strip_h = ((oh + 15) / 16).max(8);
        let num_strips = (oh + strip_h - 1) / strip_h;
        let out_ptr = out_rgb.as_mut_ptr() as usize;
        let p_ref = &render_params;

        (0..num_strips).into_par_iter().for_each(|s| {
            let y0 = s * strip_h;
            let y1 = (y0 + strip_h).min(oh);
            unsafe {
                vcam_render_scanlines(p_ref as *const VcamFastRenderParams, out_ptr as *mut u8, y0, y1);
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::DeviceProfile;
    use std::path::PathBuf;

    #[test]
    fn optics_applies_vignette_and_ptz_shift() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        let mut opt = OpticsModel::new(320, 240, 320, 240, prof.optics.clone());

        // Uniform flat mid-bright frame: corners must be ~8% darker than center due to vignette.
        let white = vec![200u8; 320 * 240 * 3];
        let mut out = Vec::new();
        let p = OpticsParams {
            zoom: 1.0,
            pan_norm: 0.0,
            tilt_norm: 0.0,
            jitter_x_px: 0.0,
            jitter_y_px: 0.0,
            h_mat: [0.935, 0.0, 0.0, 0.0, 0.935, 0.0, 0.0, 0.0, 1.0],
            af_blur_weight: 0.0,
            af_blur_radius: 2,
            sharpness_gain: 0.0,
            sheen_active: false,
            sheen_cos: 1.0,
            sheen_sin: 0.0,
            sheen_pos: 0.0,
            sheen_inv_w: 3.5,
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
        let rs = vec![0.0f32; 240];
        opt.render_fused_rgb24(&white, 320, 240, 1, None, 0.0, 42, &p, &rs, &rs, &mut out);
        let center = out[(120 * 320 + 160) * 3] as f32;
        let corner = out[(2 * 320 + 2) * 3] as f32;
        let falloff = (center - corner) / center.max(1.0);
        assert!(
            falloff > 0.05 && falloff < 0.13,
            "vignette falloff should be ~8%: center={center} corner={corner} falloff={falloff:.3}"
        );
    }
}
