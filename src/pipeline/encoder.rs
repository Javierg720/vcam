//! Stage 6: Encoder
//! Supports MJPEG (`V4L2_PIX_FMT_MJPEG`) and raw packed YUY2 (`V4L2_PIX_FMT_YUYV`):
//! - Zero B-frames (strictly intra/low-latency frames)
//! - Randomized I-frame / quantization-anchor refresh interval in [15..=30] frames
//!   (setting `is_keyframe` -> `V4L2_BUF_FLAG_KEYFRAME` and pulsing anchor quality to
//!   reproduce hardware UVC MJPEG GOP/rate-control cadence).

use crate::profile::{EncoderSpec, FOURCC_MJPG, FOURCC_YUYV};
use jpeg_encoder::{ColorType, Encoder as JpegEncoder, SamplingFactor};
use rand::RngCore;
use rayon::prelude::*;

pub struct FrameEncoder {
    spec: EncoderSpec,
    frames_since_key: u32,
    next_key_interval: u32,
    rng_state: u64,
    pub last_key_interval: u32,
}

impl FrameEncoder {
    pub fn new(spec: EncoderSpec) -> Self {
        let mut os_rng = rand::rngs::OsRng;
        let mut enc = Self {
            spec,
            frames_since_key: 0,
            next_key_interval: 20,
            rng_state: os_rng.next_u64() ^ 0xD1B5_4A32_D192_ED03,
            last_key_interval: 20,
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
        let is_keyframe = if self.frames_since_key == 0 || self.frames_since_key >= self.next_key_interval {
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
                    self.spec.mjpeg_quality.saturating_add(3).min(95)
                } else {
                    self.spec.mjpeg_quality.clamp(40, 92)
                };
                let mut jpeg = JpegEncoder::new(&mut *out, q);
                // UVC hardware MJPEG DSPs predominantly use YCbCr 4:2:2 baseline DCT
                jpeg.set_sampling_factor(SamplingFactor::R_4_2_2);
                jpeg.set_progressive(false);
                jpeg.encode(rgb, width as u16, height as u16, ColorType::Rgb)
                    .map_err(|e| format!("mjpeg encode failed: {e}"))?;
                Ok(is_keyframe)
            }
            FOURCC_YUYV => {
                encode_rgb24_to_yuyv(rgb, width, height, out);
                Ok(is_keyframe)
            }
            other => Err(format!("unsupported output fourcc 0x{other:08x}")),
        }
    }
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
            mjpeg_quality: 84,
            keyframe_interval_min: 15,
            keyframe_interval_max: 30,
        };
        let mut enc = FrameEncoder::new(spec);
        let rgb = vec![120u8; 320 * 240 * 3];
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

        enc.encode(&rgb, 320, 240, FOURCC_YUYV, &mut out).unwrap();
        assert_eq!(out.len(), 320 * 240 * 2);
    }
}
