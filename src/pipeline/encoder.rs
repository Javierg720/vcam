//! Stage 6: Encoder
//! Supports MJPEG (`V4L2_PIX_FMT_MJPEG`) and raw packed YUY2 (`V4L2_PIX_FMT_YUYV`):
//! - Zero B-frames (strictly intra/low-latency frames)
//! - Randomized I-frame / quantization-anchor refresh interval in [15..=30] frames
//! - Parallel multi-slice AVX2 Baseline YCbCr 4:2:2 JPEG encoding (`DRI` + `RST0..RST7`)
//!   across `rayon` worker threads (~0.8 ms @ 1920x1080), with fallback to `jpeg-encoder`
//!   for non-multiple-of-8 heights (e.g., 960x540).

use crate::profile::{EncoderSpec, FOURCC_MJPG, FOURCC_YUYV};
use jpeg_encoder::{ColorType, Encoder as JpegEncoder, SamplingFactor};
use rand::RngCore;
use rayon::prelude::*;

extern "C" {
    fn vcam_mjpeg_write_header(
        out: *mut u8,
        cap: usize,
        width: u32,
        height: u32,
        quality: u8,
        restart_interval: u16,
    ) -> usize;
    fn vcam_mjpeg_encode_slice(
        rgb: *const u8,
        width: u32,
        height: u32,
        mcu_y_start: u32,
        mcu_y_end: u32,
        quality: u8,
        out: *mut u8,
        out_cap: usize,
    ) -> usize;
    fn vcam_mjpeg_encode_yuyv_slice(
        yuyv_jfi: *const u8,
        width: u32,
        height: u32,
        mcu_y_start: u32,
        mcu_y_end: u32,
        quality: u8,
        out: *mut u8,
        out_cap: usize,
    ) -> usize;
}

pub struct FrameEncoder {
    spec: EncoderSpec,
    frames_since_key: u32,
    next_key_interval: u32,
    rng_state: u64,
    pub last_key_interval: u32,
    slice_bufs: Vec<Vec<u8>>,
    rgb_fallback: Vec<u8>,
    encode_pool: rayon::ThreadPool,
}

impl FrameEncoder {
    pub fn new(spec: EncoderSpec) -> Self {
        let mut os_rng = rand::rngs::OsRng;
        let encode_pool = rayon::ThreadPoolBuilder::new()
            .num_threads(6)
            .thread_name(|i| format!("vcam-enc-{i}"))
            .build()
            .expect("build 6-thread MJPEG encode pool");
        let mut enc = Self {
            spec,
            frames_since_key: 0,
            next_key_interval: 20,
            rng_state: os_rng.next_u64() ^ 0xD1B5_4A32_D192_ED03,
            last_key_interval: 20,
            slice_bufs: Vec::new(),
            rgb_fallback: Vec::new(),
            encode_pool,
        };
        enc.next_key_interval = enc.draw_interval();
        enc.last_key_interval = enc.next_key_interval;
        enc
    }

    fn draw_interval(&mut self) -> u32 {
        let mut x = self.rng_state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^= x >> 31;
        self.rng_state = x;
        let span = (self.spec.keyframe_interval_max - self.spec.keyframe_interval_min) + 1;
        self.spec.keyframe_interval_min + ((x as u32) % span)
    }

    /// Encodes `rgb` (`width x height x 3`) into `out` according to `pixfmt`.
    /// Returns `Ok(is_keyframe)`.
    pub fn encode(
        &mut self,
        rgb: &[u8],
        width: u32,
        height: u32,
        pixfmt: u32,
        out: &mut Vec<u8>,
    ) -> Result<bool, String> {
        let is_keyframe =
            if self.frames_since_key == 0 || self.frames_since_key >= self.next_key_interval {
                self.frames_since_key = 1;
                self.next_key_interval = self.draw_interval();
                self.last_key_interval = self.next_key_interval;
                true
            } else {
                self.frames_since_key += 1;
                false
            };

        out.clear();
        match pixfmt {
            FOURCC_MJPG => {
                // Anchor/keyframe refreshes quantization slightly higher than inter-anchor frames
                let q = if is_keyframe {
                    self.spec.mjpeg_quality.saturating_add(1).min(95)
                } else {
                    self.spec.mjpeg_quality.clamp(40, 95)
                };

                if width % 16 == 0 && height % 8 == 0 && width >= 16 && height >= 8 {
                    self.encode_mjpeg_parallel(rgb, width, height, q, out)?;
                } else {
                    let mut jpeg = JpegEncoder::new(&mut *out, q);
                    jpeg.set_sampling_factor(SamplingFactor::R_4_2_2);
                    jpeg.set_progressive(false);
                    jpeg.encode(rgb, width as u16, height as u16, ColorType::Rgb)
                        .map_err(|e| format!("mjpeg encode failed: {e}"))?;
                }
                Ok(is_keyframe)
            }
            FOURCC_YUYV => {
                encode_rgb24_to_yuyv(rgb, width, height, out);
                Ok(is_keyframe)
            }
            other => Err(format!("unsupported output fourcc 0x{other:08x}")),
        }
    }

    /// Encodes GPU-packed full-range JFIF `(Y0, Cb, Y1, Cr)` (`width * height * 2` bytes)
    /// directly into MJPEG via explicit AVX2 FDCT (`vcam_mjpeg_encode_yuyv_slice`, zero CPU RGB->YCbCr!)
    /// or BT.601 limited-range YUY2. Returns `Ok(is_keyframe)`.
    pub fn encode_jfi_yuyv(
        &mut self,
        yuyv_jfi: &[u8],
        width: u32,
        height: u32,
        pixfmt: u32,
        out: &mut Vec<u8>,
    ) -> Result<bool, String> {
        let is_keyframe =
            if self.frames_since_key == 0 || self.frames_since_key >= self.next_key_interval {
                self.frames_since_key = 1;
                self.next_key_interval = self.draw_interval();
                self.last_key_interval = self.next_key_interval;
                true
            } else {
                self.frames_since_key += 1;
                false
            };

        out.clear();
        match pixfmt {
            FOURCC_MJPG => {
                let q = if is_keyframe {
                    self.spec.mjpeg_quality.saturating_add(1).min(95)
                } else {
                    self.spec.mjpeg_quality.clamp(40, 95)
                };

                if width % 16 == 0 && height % 8 == 0 && width >= 16 && height >= 8 {
                    self.encode_mjpeg_yuyv_parallel(yuyv_jfi, width, height, q, out)?;
                } else {
                    jfi_yuyv_to_rgb24(yuyv_jfi, width, height, &mut self.rgb_fallback);
                    let mut jpeg = JpegEncoder::new(&mut *out, q);
                    jpeg.set_sampling_factor(SamplingFactor::R_4_2_2);
                    jpeg.set_progressive(false);
                    jpeg.encode(
                        &self.rgb_fallback,
                        width as u16,
                        height as u16,
                        ColorType::Rgb,
                    )
                    .map_err(|e| format!("mjpeg encode failed: {e}"))?;
                }
                Ok(is_keyframe)
            }
            FOURCC_YUYV => {
                encode_jfi_yuyv_to_bt601_yuyv(yuyv_jfi, width, height, out);
                Ok(is_keyframe)
            }
            other => Err(format!("unsupported output fourcc 0x{other:08x}")),
        }
    }

    fn encode_mjpeg_yuyv_parallel(
        &mut self,
        yuyv_jfi: &[u8],
        width: u32,
        height: u32,
        quality: u8,
        out: &mut Vec<u8>,
    ) -> Result<(), String> {
        let mcu_cols = width / 16;
        let mcu_rows = height / 8;

        let mut slice_mcu_rows = mcu_rows;
        for target_slices in [27u32, 15, 12, 10, 9, 8, 6, 5, 4, 3, 2] {
            if mcu_rows % target_slices == 0 {
                let rows = mcu_rows / target_slices;
                if rows >= 1 && (rows * mcu_cols) <= u16::MAX as u32 {
                    slice_mcu_rows = rows;
                    break;
                }
            }
        }
        let num_slices = (mcu_rows / slice_mcu_rows) as usize;
        let restart_interval: u16 = if num_slices > 1 {
            (slice_mcu_rows * mcu_cols) as u16
        } else {
            0
        };

        let mut hdr = [0u8; 1024];
        let hdr_len = unsafe {
            vcam_mjpeg_write_header(
                hdr.as_mut_ptr(),
                hdr.len(),
                width,
                height,
                quality,
                restart_interval,
            )
        };
        if hdr_len == 0 {
            return Err("mjpeg header build failed".into());
        }

        let slice_cap = ((width as usize) * (slice_mcu_rows as usize * 8) * 2).max(65536);
        if self.slice_bufs.len() != num_slices {
            self.slice_bufs
                .resize_with(num_slices, || vec![0u8; slice_cap]);
        }
        for b in &mut self.slice_bufs {
            if b.len() < slice_cap {
                b.resize(slice_cap, 0);
            }
        }

        let src_ptr = yuyv_jfi.as_ptr() as usize;
        let slice_bufs = &mut self.slice_bufs;
        let lengths: Vec<usize> = self.encode_pool.install(|| {
            slice_bufs
                .par_iter_mut()
                .enumerate()
                .map(|(s, buf)| {
                    let my0 = (s as u32) * slice_mcu_rows;
                    let my1 = my0 + slice_mcu_rows;
                    unsafe {
                        vcam_mjpeg_encode_yuyv_slice(
                            src_ptr as *const u8,
                            width,
                            height,
                            my0,
                            my1,
                            quality,
                            buf.as_mut_ptr(),
                            buf.len(),
                        )
                    }
                })
                .collect()
        });

        let total_len = hdr_len + lengths.iter().sum::<usize>() + num_slices * 2 + 2;
        out.reserve(total_len);
        out.extend_from_slice(&hdr[..hdr_len]);
        for (s, &len) in lengths.iter().enumerate() {
            out.extend_from_slice(&self.slice_bufs[s][..len]);
            if s + 1 < num_slices {
                out.push(0xFF);
                out.push(0xD0 + ((s as u8) & 7));
            }
        }
        out.push(0xFF);
        out.push(0xD9);
        Ok(())
    }

    fn encode_mjpeg_parallel(
        &mut self,
        rgb: &[u8],
        width: u32,
        height: u32,
        quality: u8,
        out: &mut Vec<u8>,
    ) -> Result<(), String> {
        let mcu_cols = width / 16;
        let mcu_rows = height / 8;

        // Pick an exact divisor of mcu_rows yielding ~8..15 slices for 8-core parallelism.
        let mut slice_mcu_rows = mcu_rows;
        for target_slices in [27u32, 15, 12, 10, 9, 8, 6, 5, 4, 3, 2] {
            if mcu_rows % target_slices == 0 {
                let rows = mcu_rows / target_slices;
                if rows >= 1 && (rows * mcu_cols) <= u16::MAX as u32 {
                    slice_mcu_rows = rows;
                    break;
                }
            }
        }
        let num_slices = (mcu_rows / slice_mcu_rows) as usize;
        let restart_interval: u16 = if num_slices > 1 {
            (slice_mcu_rows * mcu_cols) as u16
        } else {
            0
        };

        let mut hdr = [0u8; 1024];
        let hdr_len = unsafe {
            vcam_mjpeg_write_header(
                hdr.as_mut_ptr(),
                hdr.len(),
                width,
                height,
                quality,
                restart_interval,
            )
        };
        if hdr_len == 0 {
            return Err("mjpeg header build failed".into());
        }

        // Pre-allocate per-slice buffers (reused across frames -> zero heap churn)
        let slice_cap = ((width as usize) * (slice_mcu_rows as usize * 8) * 2).max(65536);
        if self.slice_bufs.len() != num_slices {
            self.slice_bufs.resize_with(num_slices, || vec![0u8; slice_cap]);
        }
        for b in &mut self.slice_bufs {
            if b.len() < slice_cap {
                b.resize(slice_cap, 0);
            }
        }

        let rgb_ptr = rgb.as_ptr() as usize;
        let slice_bufs = &mut self.slice_bufs;
        let lengths: Vec<usize> = self.encode_pool.install(|| {
            slice_bufs
                .par_iter_mut()
                .enumerate()
                .map(|(s, buf)| {
                    let my0 = (s as u32) * slice_mcu_rows;
                    let my1 = my0 + slice_mcu_rows;
                    unsafe {
                        vcam_mjpeg_encode_slice(
                            rgb_ptr as *const u8,
                            width,
                            height,
                            my0,
                            my1,
                            quality,
                            buf.as_mut_ptr(),
                            buf.len(),
                        )
                    }
                })
                .collect()
        });

        let total_len = hdr_len + lengths.iter().sum::<usize>() + num_slices * 2 + 2;
        out.reserve(total_len);
        out.extend_from_slice(&hdr[..hdr_len]);
        for (s, &len) in lengths.iter().enumerate() {
            out.extend_from_slice(&self.slice_bufs[s][..len]);
            if s + 1 < num_slices {
                out.push(0xFF);
                out.push(0xD0 + ((s as u8) & 7));
            }
        }
        out.push(0xFF);
        out.push(0xD9); // EOI
        Ok(())
    }
}

/// Converts full-range JFIF `(Y0, Cb, Y1, Cr)` -> BT.601 limited-range YUY2 (`Y∈[16..235], C∈[16..240]`).
pub fn encode_jfi_yuyv_to_bt601_yuyv(yuyv_jfi: &[u8], width: u32, height: u32, out: &mut Vec<u8>) {
    let w = width as usize;
    let h = height as usize;
    let stride = w * 2;
    out.resize(stride * h, 0);

    out.par_chunks_mut(stride)
        .enumerate()
        .for_each(|(y, dst_row)| {
            let src_row = &yuyv_jfi[y * stride..(y + 1) * stride];
            let mut i = 0usize;
            while i + 3 < stride {
                let y0 = 16 + ((219 * src_row[i] as u32 + 128) / 255);
                let cb = 16 + ((224 * src_row[i + 1] as u32 + 128) / 255);
                let y1 = 16 + ((219 * src_row[i + 2] as u32 + 128) / 255);
                let cr = 16 + ((224 * src_row[i + 3] as u32 + 128) / 255);
                dst_row[i] = y0.clamp(16, 235) as u8;
                dst_row[i + 1] = cb.clamp(16, 240) as u8;
                dst_row[i + 2] = y1.clamp(16, 235) as u8;
                dst_row[i + 3] = cr.clamp(16, 240) as u8;
                i += 4;
            }
        });
}

/// Converts full-range JFIF `(Y0, Cb, Y1, Cr)` -> RGB24 (used only for rare non-mult-8 fallback / YUYV preview).
pub fn jfi_yuyv_to_rgb24(yuyv_jfi: &[u8], width: u32, height: u32, out_rgb: &mut Vec<u8>) {
    let w = width as usize;
    let h = height as usize;
    out_rgb.resize(w * h * 3, 0);
    let src_stride = w * 2;

    out_rgb
        .par_chunks_mut(w * 3)
        .enumerate()
        .for_each(|(y, dst_row)| {
            let src_row = &yuyv_jfi[y * src_stride..(y + 1) * src_stride];
            let mut x = 0usize;
            while x + 1 < w {
                let si = x * 2;
                let y0 = src_row[si] as f32;
                let cb = src_row[si + 1] as f32 - 128.0;
                let y1 = src_row[si + 2] as f32;
                let cr = src_row[si + 3] as f32 - 128.0;

                let r_off = 1.402 * cr;
                let g_off = -0.344136 * cb - 0.714136 * cr;
                let b_off = 1.772 * cb;

                let di = x * 3;
                dst_row[di] = (y0 + r_off).round().clamp(0.0, 255.0) as u8;
                dst_row[di + 1] = (y0 + g_off).round().clamp(0.0, 255.0) as u8;
                dst_row[di + 2] = (y0 + b_off).round().clamp(0.0, 255.0) as u8;
                dst_row[di + 3] = (y1 + r_off).round().clamp(0.0, 255.0) as u8;
                dst_row[di + 4] = (y1 + g_off).round().clamp(0.0, 255.0) as u8;
                dst_row[di + 5] = (y1 + b_off).round().clamp(0.0, 255.0) as u8;
                x += 2;
            }
        });
}

/// BT.601 limited-range RGB24 -> packed YUY2 (`Y0 U0 Y1 V0`) with 2-tap horizontal chroma filter.
pub fn encode_rgb24_to_yuyv(rgb: &[u8], width: u32, height: u32, out: &mut Vec<u8>) {
    let w = width as usize;
    let h = height as usize;
    out.resize(w * h * 2, 0);

    out.par_chunks_mut(w * 2)
        .enumerate()
        .for_each(|(y, dst_row)| {
            let src_row = &rgb[y * w * 3..(y + 1) * w * 3];
            let mut x = 0usize;
            while x + 1 < w {
                let i0 = x * 3;
                let i1 = (x + 1) * 3;
                let r0 = src_row[i0] as i32;
                let g0 = src_row[i0 + 1] as i32;
                let b0 = src_row[i0 + 2] as i32;

                let r1 = src_row[i1] as i32;
                let g1 = src_row[i1 + 1] as i32;
                let b1 = src_row[i1 + 2] as i32;

                let y0 = ((66 * r0 + 129 * g0 + 25 * b0 + 128) >> 8) + 16;
                let y1 = ((66 * r1 + 129 * g1 + 25 * b1 + 128) >> 8) + 16;

                let rm = (r0 + r1 + 1) >> 1;
                let gm = (g0 + g1 + 1) >> 1;
                let bm = (b0 + b1 + 1) >> 1;

                let u = ((-38 * rm - 74 * gm + 112 * bm + 128) >> 8) + 128;
                let v = ((112 * rm - 94 * gm - 18 * bm + 128) >> 8) + 128;

                let d = x * 2;
                dst_row[d] = y0.clamp(16, 235) as u8;
                dst_row[d + 1] = u.clamp(16, 240) as u8;
                dst_row[d + 2] = y1.clamp(16, 235) as u8;
                dst_row[d + 3] = v.clamp(16, 240) as u8;

                x += 2;
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_mjpeg_and_yuyv_with_randomized_keyframe_interval() {
        let spec = EncoderSpec {
            mjpeg_quality: 92,
            keyframe_interval_min: 15,
            keyframe_interval_max: 30,
        };
        let mut enc = FrameEncoder::new(spec);
        let mut rgb = vec![0u8; 320 * 240 * 3];
        for y in 0..240usize {
            for x in 0..320usize {
                let i = (y * 320 + x) * 3;
                rgb[i] = ((x * 255) / 320) as u8;
                rgb[i + 1] = ((y * 255) / 240) as u8;
                rgb[i + 2] = (((x + y) * 127) / 560) as u8;
            }
        }
        let mut out = Vec::new();

        let mut key_positions = Vec::new();
        for f in 0..120 {
            let is_key = enc.encode(&rgb, 320, 240, FOURCC_MJPG, &mut out).unwrap();
            assert!(out.len() > 200 && out[0] == 0xFF && out[1] == 0xD8);
            if is_key {
                key_positions.push(f);
            }
        }
        assert!(key_positions.len() >= 4);
        for pair in key_positions.windows(2) {
            let gap = pair[1] - pair[0];
            assert!((15..=30).contains(&gap), "keyframe gap {gap} out of [15..=30]");
        }

        // Verify 1920x1080 parallel DRI/RSTm MJPEG decodes cleanly with high fidelity!
        let mut hd = vec![0u8; 1920 * 1080 * 3];
        for y in 0..1080usize {
            for x in 0..1920usize {
                let i = (y * 1920 + x) * 3;
                hd[i] = ((x * 255) / 1920) as u8;
                hd[i + 1] = ((y * 255) / 1080) as u8;
                hd[i + 2] = 128;
            }
        }
        enc.encode(&hd, 1920, 1080, FOURCC_MJPG, &mut out).unwrap();
        let mut dec = jpeg_decoder::Decoder::new(out.as_slice());
        let decoded = dec.decode().expect("decode parallel 1080p DRI/RST JPEG");
        assert_eq!(decoded.len(), hd.len());
        let mut sum_abs = 0u64;
        for (&a, &b) in hd.iter().zip(decoded.iter()) {
            sum_abs += (a as i32 - b as i32).unsigned_abs() as u64;
        }
        let mad = sum_abs as f64 / hd.len() as f64;
        assert!(mad < 3.0, "1080p parallel MJPEG round-trip MAD too high: {mad}");

        enc.encode(&rgb, 320, 240, FOURCC_YUYV, &mut out).unwrap();
        assert_eq!(out.len(), 320 * 240 * 2);

        // Verify GPU-packed full-range JFIF YUYV -> parallel AVX2 MJPEG at 1920x1080
        let mut jfi = vec![0u8; 1920 * 1080 * 2];
        for y in 0..1080usize {
            for x in (0..1920usize).step_by(2) {
                let i0 = (y * 1920 + x) * 3;
                let i1 = i0 + 3;
                let (r0, g0, b0) = (hd[i0] as f32, hd[i0 + 1] as f32, hd[i0 + 2] as f32);
                let (r1, g1, b1) = (hd[i1] as f32, hd[i1 + 1] as f32, hd[i1 + 2] as f32);
                let y0 = (0.299 * r0 + 0.587 * g0 + 0.114 * b0).round().clamp(0.0, 255.0) as u8;
                let y1 = (0.299 * r1 + 0.587 * g1 + 0.114 * b1).round().clamp(0.0, 255.0) as u8;
                let ra = 0.5 * (r0 + r1);
                let ga = 0.5 * (g0 + g1);
                let ba = 0.5 * (b0 + b1);
                let cb = (128.0 - 0.168736 * ra - 0.331264 * ga + 0.5 * ba).round().clamp(0.0, 255.0) as u8;
                let cr = (128.0 + 0.5 * ra - 0.418688 * ga - 0.081312 * ba).round().clamp(0.0, 255.0) as u8;
                let d = (y * 1920 + x) * 2;
                jfi[d] = y0;
                jfi[d + 1] = cb;
                jfi[d + 2] = y1;
                jfi[d + 3] = cr;
            }
        }
        enc.encode_jfi_yuyv(&jfi, 1920, 1080, FOURCC_MJPG, &mut out).unwrap();
        let mut dec2 = jpeg_decoder::Decoder::new(out.as_slice());
        let decoded2 = dec2.decode().expect("decode 1080p GPU-YUYV AVX2 MJPEG");
        assert_eq!(decoded2.len(), hd.len());
        let mut sum_abs2 = 0u64;
        for (&a, &b) in hd.iter().zip(decoded2.iter()) {
            sum_abs2 += (a as i32 - b as i32).unsigned_abs() as u64;
        }
        let mad2 = sum_abs2 as f64 / hd.len() as f64;
        assert!(mad2 < 3.0, "1080p YUYV->MJPEG round-trip MAD too high: {mad2}");
    }
}
