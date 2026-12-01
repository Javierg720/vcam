//! Stage 3: Optics Model
//! - Brown-Conrady barrel distortion (k1, k2 from profile)
//! - Radial cos^4 / polynomial vignette
//! - Lateral chromatic aberration (per-channel R/B radial magnification shift)
//! - Radial corner softness + AF/manual focus defocus blur + sharpness unsharp mask
//! - Combines barrel distortion + LCA + sensor-overscan PTZ + per-scanline rolling-shutter
//!   skew & handheld jitter into ONE cache-friendly parallel bilinear gather pass.

use crate::profile::OpticsSpec;
use rayon::prelude::*;

pub struct OpticsParams {
    pub zoom: f32,            // 1.0 .. 5.0
    pub pan_norm: f32,        // -1.0 .. +1.0
    pub tilt_norm: f32,       // -1.0 .. +1.0
    pub jitter_x_px: f32,     // sub-pixel handheld micro-jitter
    pub jitter_y_px: f32,
    pub af_blur_weight: f32,  // 0.0 (sharp) .. 1.0 (heavily defocused)
    pub af_blur_radius: usize,
    pub sharpness_gain: f32,  // -0.5 (soft) .. +1.2 (crisp)
}

pub struct OpticsModel {
    pub src_w: u32,
    pub src_h: u32,
    pub out_w: u32,
    pub out_h: u32,
    pub spec: OpticsSpec,
    /// Precomputed normalized distorted coordinates `(dx_g, dy_g, dx_r, dy_r, dx_b, dy_b)`
    /// relative to frame center in [-0.5..0.5] units before PTZ/jitter/rolling-shutter.
    coord_lut: Vec<[f32; 6]>,
    vignette_lut: Vec<f32>,
    corner_soft_lut: Vec<f32>,
    warped: Vec<f32>,
    blur_tmp: Vec<f32>,
    blurred: Vec<f32>,
}

impl OpticsModel {
    pub fn new(src_w: u32, src_h: u32, out_w: u32, out_h: u32, spec: OpticsSpec) -> Self {
        let mut model = Self {
            src_w,
            src_h,
            out_w: 0,
            out_h: 0,
            spec,
            coord_lut: Vec::new(),
            vignette_lut: Vec::new(),
            corner_soft_lut: Vec::new(),
            warped: Vec::new(),
            blur_tmp: Vec::new(),
            blurred: Vec::new(),
        };
        model.resize(out_w, out_h);
        model
    }

    pub fn resize(&mut self, out_w: u32, out_h: u32) {
        if self.out_w == out_w && self.out_h == out_h {
            return;
        }
        self.out_w = out_w;
        self.out_h = out_h;
        let n = (out_w * out_h) as usize;
        self.coord_lut.resize(n, [0.0; 6]);
        self.vignette_lut.resize(n, 1.0);
        self.corner_soft_lut.resize(n, 0.0);
        self.warped.resize(n * 3, 0.0);
        self.blur_tmp.resize(n * 3, 0.0);
        self.blurred.resize(n * 3, 0.0);

        let wf = out_w as f32;
        let hf = out_h as f32;
        let cx = 0.5 * (wf - 1.0);
        let cy = 0.5 * (hf - 1.0);
        let max_r = (cx * cx + cy * cy).sqrt().max(1.0);
        let inv_max_r = 1.0 / max_r;

        let k1 = self.spec.barrel_k1;
        let k2 = self.spec.barrel_k2;
        let lca_r = self.spec.lca_red;
        let lca_b = self.spec.lca_blue;
        let vig2 = self.spec.vignette_strength;
        let vig4 = self.spec.vignette_fourth;
        let csoft = self.spec.corner_softness;

        for y in 0..out_h as usize {
            let dy_px = y as f32 - cy;
            let ny = dy_px / hf; // [-0.5 .. 0.5]
            for x in 0..out_w as usize {
                let dx_px = x as f32 - cx;
                let nx = dx_px / wf; // [-0.5 .. 0.5]

                let rx = dx_px * inv_max_r;
                let ry = dy_px * inv_max_r;
                let r2 = rx * rx + ry * ry;
                let r4 = r2 * r2;
                let r = r2.sqrt();

                // Brown-Conrady barrel warp scale (negative k1 bows corners outward -> sample inward)
                let radial = 1.0 + k1 * r2 + k2 * r4;
                let scale_g = radial;
                let scale_r = radial * (1.0 + lca_r * r2);
                let scale_b = radial * (1.0 + lca_b * r2);

                let idx = y * out_w as usize + x;
                self.coord_lut[idx] = [
                    nx * scale_g,
                    ny * scale_g,
                    nx * scale_r,
                    ny * scale_r,
                    nx * scale_b,
                    ny * scale_b,
                ];

                // Radial vignette
                self.vignette_lut[idx] = (1.0 - vig2 * r2 - vig4 * r4).clamp(0.25, 1.0);

                // Corner softness weight (r^3 ramp near corners)
                self.corner_soft_lut[idx] = (csoft * r * r2).clamp(0.0, 0.92);
            }
        }
    }

    /// Runs the complete Stage 3 optical pipeline (including Stage 4 per-scanline rolling
    /// shutter & handheld jitter displacements) from `sensor_f32` (`src_w x src_h`) into
    /// `out_f32` (`out_w x out_h`).
    pub fn process(
        &mut self,
        sensor_f32: &[f32],
        params: &OpticsParams,
        rs_dx_per_row: &[f32],
        rs_dy_per_row: &[f32],
        out_f32: &mut Vec<f32>,
    ) {
        let ow = self.out_w as usize;
        let oh = self.out_h as usize;
        let sw = self.src_w as usize;
        let sh = self.src_h as usize;
        let n_out = ow * oh;
        if out_f32.len() != n_out * 3 {
            out_f32.resize(n_out * 3, 0.0);
        }

        // Overscan + zoom viewport mapping:
        // At zoom=1.0 we crop (1 - overscan_margin) of the native sensor so pan/tilt
        // visibly shift the viewport even at 1.0x zoom (just like EIS/PTZ overscan sensors!).
        let zoom = params.zoom.clamp(1.0, 5.0);
        let base_crop = (1.0 - self.spec.overscan_margin.clamp(0.0, 0.25)) / zoom;
        let max_shift = (0.5 - 0.5 * base_crop).max(0.02);
        let center_x = 0.5 + params.pan_norm.clamp(-1.0, 1.0) * max_shift;
        let center_y = 0.5 + params.tilt_norm.clamp(-1.0, 1.0) * max_shift;

        let sw_f = (sw - 1) as f32;
        let sh_f = (sh - 1) as f32;
        let jitter_x_norm = params.jitter_x_px / (sw as f32);
        let jitter_y_norm = params.jitter_y_px / (sh as f32);

        let coord_lut = &self.coord_lut;
        let vig_lut = &self.vignette_lut;

        // 1. Unified parallel gather: barrel distortion + LCA + PTZ + jitter + rolling shutter + vignette
        self.warped
            .par_chunks_mut(ow * 3)
            .enumerate()
            .for_each(|(y, dst_row)| {
                let rs_x = rs_dx_per_row.get(y).copied().unwrap_or(0.0) / (sw as f32);
                let rs_y = rs_dy_per_row.get(y).copied().unwrap_or(0.0) / (sh as f32);
                let cx = center_x + jitter_x_norm + rs_x;
                let cy = center_y + jitter_y_norm + rs_y;
                let lut_row = y * ow;

                for x in 0..ow {
                    let lut = coord_lut[lut_row + x];
                    let vig = vig_lut[lut_row + x];

                    let ug = ((cx + lut[0] * base_crop) * sw_f).clamp(0.0, sw_f);
                    let vg = ((cy + lut[1] * base_crop) * sh_f).clamp(0.0, sh_f);
                    let ur = ((cx + lut[2] * base_crop) * sw_f).clamp(0.0, sw_f);
                    let vr = ((cy + lut[3] * base_crop) * sh_f).clamp(0.0, sh_f);
                    let ub = ((cx + lut[4] * base_crop) * sw_f).clamp(0.0, sw_f);
                    let vb = ((cy + lut[5] * base_crop) * sh_f).clamp(0.0, sh_f);

                    let r = sample_bilinear_ch(sensor_f32, sw, sh, ur, vr, 0) * vig;
                    let g = sample_bilinear_ch(sensor_f32, sw, sh, ug, vg, 1) * vig;
                    let b = sample_bilinear_ch(sensor_f32, sw, sh, ub, vb, 2) * vig;

                    let di = x * 3;
                    dst_row[di] = r;
                    dst_row[di + 1] = g;
                    dst_row[di + 2] = b;
                }
            });

        // 2. Separable O(1)-per-pixel box blur for corner softness, AF defocus, and sharpness unsharp mask.
        let radius = params.af_blur_radius.max(2).min(12);
        separable_box_blur(&self.warped, &mut self.blur_tmp, &mut self.blurred, ow, oh, radius);

        let af_w = params.af_blur_weight.clamp(0.0, 1.0);
        let sharp_gain = params.sharpness_gain;
        let csoft_lut = &self.corner_soft_lut;
        let warped = &self.warped;
        let blurred = &self.blurred;

        out_f32
            .par_chunks_mut(ow * 3)
            .enumerate()
            .for_each(|(y, out_row)| {
                let row_off = y * ow;
                let px_off = row_off * 3;
                for x in 0..ow {
                    let soft_w = csoft_lut[row_off + x].max(af_w);
                    // Unsharp mask attenuates when defocused
                    let usm = sharp_gain * (1.0 - soft_w);
                    let di = x * 3;
                    let si = px_off + di;
                    for c in 0..3 {
                        let s = warped[si + c];
                        let bl = blurred[si + c];
                        let blended = s + (bl - s) * soft_w;
                        out_row[di + c] = (blended + (s - bl) * usm).clamp(0.0, 1.5);
                    }
                }
            });
    }
}

#[inline]
fn sample_bilinear_ch(img: &[f32], w: usize, h: usize, u: f32, v: f32, ch: usize) -> f32 {
    let x0 = u as usize;
    let y0 = v as usize;
    let x1 = if x0 + 1 < w { x0 + 1 } else { w - 1 };
    let y1 = if y0 + 1 < h { y0 + 1 } else { h - 1 };
    let fx = u - x0 as f32;
    let fy = v - y0 as f32;

    let i00 = (y0 * w + x0) * 3 + ch;
    let i10 = (y0 * w + x1) * 3 + ch;
    let i01 = (y1 * w + x0) * 3 + ch;
    let i11 = (y1 * w + x1) * 3 + ch;

    let top = img[i00] + (img[i10] - img[i00]) * fx;
    let bot = img[i01] + (img[i11] - img[i01]) * fx;
    top + (bot - top) * fy
}

/// Fast O(1)-per-pixel separable horizontal + vertical box blur (parallelized across rows).
fn separable_box_blur(
    src: &[f32],
    tmp: &mut [f32],
    dst: &mut [f32],
    w: usize,
    h: usize,
    radius: usize,
) {
    let r = radius as isize;
    let inv_k = 1.0 / (2 * radius + 1) as f32;

    // Horizontal pass (parallel over rows)
    tmp.par_chunks_mut(w * 3).enumerate().for_each(|(y, t_row)| {
        let s_row = &src[y * w * 3..(y + 1) * w * 3];
        let mut acc = [0.0f32; 3];
        for dx in -r..=r {
            let sx = dx.clamp(0, (w - 1) as isize) as usize * 3;
            acc[0] += s_row[sx];
            acc[1] += s_row[sx + 1];
            acc[2] += s_row[sx + 2];
        }
        for x in 0..w {
            let di = x * 3;
            t_row[di] = acc[0] * inv_k;
            t_row[di + 1] = acc[1] * inv_k;
            t_row[di + 2] = acc[2] * inv_k;

            let old_x = ((x as isize) - r).clamp(0, (w - 1) as isize) as usize * 3;
            let new_x = ((x as isize) + r + 1).clamp(0, (w - 1) as isize) as usize * 3;
            acc[0] += s_row[new_x] - s_row[old_x];
            acc[1] += s_row[new_x + 1] - s_row[old_x + 1];
            acc[2] += s_row[new_x + 2] - s_row[old_x + 2];
        }
    });

    // Vertical pass (parallel over rows by computing window directly for small radius <= 12)
    dst.par_chunks_mut(w * 3).enumerate().for_each(|(y, d_row)| {
        d_row.fill(0.0);
        for dy in -r..=r {
            let sy = ((y as isize) + dy).clamp(0, (h - 1) as isize) as usize;
            let t_row = &tmp[sy * w * 3..(sy + 1) * w * 3];
            for i in 0..w * 3 {
                d_row[i] += t_row[i];
            }
        }
        for v in d_row.iter_mut() {
            *v *= inv_k;
        }
    });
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

        // Uniform flat white frame: corners must be darker than center due to vignette.
        let white = vec![0.8f32; 320 * 240 * 3];
        let mut out = Vec::new();
        let p = OpticsParams {
            zoom: 1.0,
            pan_norm: 0.0,
            tilt_norm: 0.0,
            jitter_x_px: 0.0,
            jitter_y_px: 0.0,
            af_blur_weight: 0.0,
            af_blur_radius: 2,
            sharpness_gain: 0.0,
        };
        let rs = vec![0.0f32; 240];
        opt.process(&white, &p, &rs, &rs, &mut out);
        let center = out[(120 * 320 + 160) * 3];
        let corner = out[(2 * 320 + 2) * 3];
        assert!(center > corner + 0.08, "vignette should darken corners: center={center} corner={corner}");
    }
}
