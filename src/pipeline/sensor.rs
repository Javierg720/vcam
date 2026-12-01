//! Stage 2: Sensor Model
//! - Deterministic per-unit fixed-pattern noise (DSNU + PRNU + column ADC bias) seeded
//!   from the profile's 64-bit `sensor_seed` and persisted to disk (`var/sensors/*.fpn`).
//! - Dynamic shot + read noise scaled by a simulated ISO that rises as scene luma falls.
//! - Black-level pedestal.

use crate::profile::{DeviceProfile, SensorSpec};
use rand::RngCore;
use rand::SeedableRng;
use rand_chacha::ChaCha20Rng;
use rayon::prelude::*;
use std::fs::{self, File};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

const FPN_MAGIC: &[u8; 8] = b"VCAMFPN1";

pub struct SensorModel {
    #[allow(dead_code)]
    pub width: u32,
    #[allow(dead_code)]
    pub height: u32,
    pub spec: SensorSpec,
    /// Per-pixel PRNU multiplicative gain (~1.0 +/- prnu_sigma)
    #[allow(dead_code)]
    pub prnu: Vec<f32>,
    /// Per-pixel DSNU additive offset + column ADC fixed bias
    #[allow(dead_code)]
    pub dsnu: Vec<f32>,
    /// Compact quantized FPN pairs `[prnu_q7, dsnu_q7]` for the <6ms fused GPU/SIMD hot path
    pub fpn_q7: Vec<i8>,
    #[allow(dead_code)]
    pub fpn_path: PathBuf,
    pub last_iso: f32,
    pub last_scene_luma: f32,
    frame_counter: u64,
    entropy_salt: u64,
}

impl SensorModel {
    pub fn load_or_create(root: &Path, profile: &DeviceProfile) -> Result<Self, String> {
        let w = profile.native_mode.width;
        let h = profile.native_mode.height;
        let dir = root.join("var").join("sensors");
        fs::create_dir_all(&dir)
            .map_err(|e| format!("create sensor cache dir {}: {e}", dir.display()))?;
        let fpn_path = dir.join(format!(
            "{}_{:016x}_{}x{}.fpn",
            profile.id, profile.sensor_seed, w, h
        ));

        let (prnu, dsnu) = match Self::try_load_fpn(&fpn_path, profile.sensor_seed, w, h) {
            Some(fields) => {
                eprintln!("[vcam:sensor] loaded persisted FPN field {}", fpn_path.display());
                fields
            }
            None => {
                let fields = Self::generate_fpn(profile.sensor_seed, w, h, &profile.sensor);
                Self::save_fpn(&fpn_path, profile.sensor_seed, w, h, &fields.0, &fields.1)?;
                eprintln!("[vcam:sensor] generated & persisted FPN field {}", fpn_path.display());
                fields
            }
        };

        // Pack persisted PRNU/DSNU into compact i8 pairs (4 MB at 1080p) for L3-friendly fused rendering
        let mut fpn_q7 = Vec::with_capacity(prnu.len() * 2);
        for (&g, &d) in prnu.iter().zip(dsnu.iter()) {
            let pq = (((g - 1.0) / 0.08) * 127.0).round().clamp(-127.0, 127.0) as i8;
            let dq = ((d / 0.05) * 127.0).round().clamp(-127.0, 127.0) as i8;
            fpn_q7.push(pq);
            fpn_q7.push(dq);
        }

        // Live per-process entropy salt (OS RNG XOR monotonic clock) so two runs
        // of an identical source NEVER produce identical dynamic shot noise.
        let mut os_rng = rand::rngs::OsRng;
        let salt = os_rng.next_u64() ^ monotonic_ns();

        Ok(Self {
            width: w,
            height: h,
            spec: profile.sensor.clone(),
            prnu,
            dsnu,
            fpn_q7,
            fpn_path,
            last_iso: profile.sensor.iso_base,
            last_scene_luma: profile.sensor.luma_ref,
            frame_counter: 0,
            entropy_salt: salt,
        })
    }

    /// Updates simulated ISO telemetry from scene luma and returns a fresh per-frame entropy seed.
    pub fn next_frame_seed(&mut self, scene_luma: f32, manual_iso_mult: f32) -> u64 {
        self.last_scene_luma = scene_luma;
        let luma_ratio = self.spec.luma_ref / scene_luma.max(0.035);
        self.last_iso = (self.spec.iso_base * luma_ratio.powf(1.35) * manual_iso_mult)
            .clamp(self.spec.iso_base, self.spec.iso_max);
        self.frame_counter = self.frame_counter.wrapping_add(1);
        self.entropy_salt
            .wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ monotonic_ns()
            ^ self.frame_counter.wrapping_mul(0xBF58_476D_1CE4_E5B9)
    }

    fn generate_fpn(seed: u64, w: u32, h: u32, spec: &SensorSpec) -> (Vec<f32>, Vec<f32>) {
        let mut rng = ChaCha20Rng::seed_from_u64(seed);
        let n = (w * h) as usize;
        let mut col_bias = vec![0.0f32; w as usize];
        for b in &mut col_bias {
            *b = box_muller(&mut rng) * spec.col_fpn_sigma;
        }
        let mut prnu = Vec::with_capacity(n);
        let mut dsnu = Vec::with_capacity(n);
        for y in 0..h as usize {
            for x in 0..w as usize {
                let g = (1.0 + box_muller(&mut rng) * spec.prnu_sigma).clamp(0.92, 1.08);
                let mut d = box_muller(&mut rng) * spec.dsnu_sigma + col_bias[x];
                // Rare warm pixel (~0.002% of pixels, fixed for unit lifetime)
                if (rng.next_u32() & 0xFFFF) == 0 {
                    d += 0.045 + (y as f32 % 3.0) * 0.01;
                }
                prnu.push(g);
                dsnu.push(d);
            }
        }
        (prnu, dsnu)
    }

    fn save_fpn(
        path: &Path,
        seed: u64,
        w: u32,
        h: u32,
        prnu: &[f32],
        dsnu: &[f32],
    ) -> Result<(), String> {
        let tmp = path.with_extension("fpn.tmp");
        let mut f = File::create(&tmp).map_err(|e| format!("create {}: {e}", tmp.display()))?;
        f.write_all(FPN_MAGIC).map_err(|e| e.to_string())?;
        f.write_all(&seed.to_le_bytes()).map_err(|e| e.to_string())?;
        f.write_all(&w.to_le_bytes()).map_err(|e| e.to_string())?;
        f.write_all(&h.to_le_bytes()).map_err(|e| e.to_string())?;

        let prnu_bytes: &[u8] =
            unsafe { std::slice::from_raw_parts(prnu.as_ptr() as *const u8, prnu.len() * 4) };
        let dsnu_bytes: &[u8] =
            unsafe { std::slice::from_raw_parts(dsnu.as_ptr() as *const u8, dsnu.len() * 4) };
        f.write_all(prnu_bytes).map_err(|e| e.to_string())?;
        f.write_all(dsnu_bytes).map_err(|e| e.to_string())?;
        f.sync_all().map_err(|e| e.to_string())?;
        fs::rename(&tmp, path).map_err(|e| format!("rename fpn cache: {e}"))?;
        Ok(())
    }

    fn try_load_fpn(path: &Path, expected_seed: u64, w: u32, h: u32) -> Option<(Vec<f32>, Vec<f32>)> {
        let mut f = File::open(path).ok()?;
        let mut hdr = [0u8; 24];
        f.read_exact(&mut hdr).ok()?;
        if &hdr[0..8] != FPN_MAGIC {
            return None;
        }
        let seed = u64::from_le_bytes(hdr[8..16].try_into().ok()?);
        let fw = u32::from_le_bytes(hdr[16..20].try_into().ok()?);
        let fh = u32::from_le_bytes(hdr[20..24].try_into().ok()?);
        if seed != expected_seed || fw != w || fh != h {
            return None;
        }
        let n = (w * h) as usize;
        let mut prnu = vec![0.0f32; n];
        let mut dsnu = vec![0.0f32; n];
        let prnu_bytes: &mut [u8] =
            unsafe { std::slice::from_raw_parts_mut(prnu.as_mut_ptr() as *mut u8, n * 4) };
        let dsnu_bytes: &mut [u8] =
            unsafe { std::slice::from_raw_parts_mut(dsnu.as_mut_ptr() as *mut u8, n * 4) };
        f.read_exact(prnu_bytes).ok()?;
        f.read_exact(dsnu_bytes).ok()?;
        Some((prnu, dsnu))
    }

    /// Processes native RGB24 input into linear-ish `f32` sensor frame (`out_f32`, len = w*h*3):
    /// applies per-unit PRNU/DSNU, dynamic ISO-scaled shot & read noise, and black-level pedestal.
    #[allow(dead_code)]
    pub fn process(&mut self, src_rgb: &[u8], manual_iso_mult: f32, out_f32: &mut Vec<f32>) {
        let n_pix = (self.width * self.height) as usize;
        if out_f32.len() != n_pix * 3 {
            out_f32.resize(n_pix * 3, 0.0);
        }

        // 1. Estimate mean scene luma (fast stride-16 scan)
        let mut luma_sum = 0.0f64;
        let mut count = 0usize;
        let mut i = 0usize;
        while i + 2 < src_rgb.len() {
            let r = src_rgb[i] as f64;
            let g = src_rgb[i + 1] as f64;
            let b = src_rgb[i + 2] as f64;
            luma_sum += (0.299 * r + 0.587 * g + 0.114 * b) / 255.0;
            count += 1;
            i += 48; // every 16th pixel
        }
        let scene_luma = if count > 0 {
            (luma_sum / count as f64) as f32
        } else {
            self.spec.luma_ref
        };
        self.last_scene_luma = scene_luma;

        // 2. Simulated ISO rises as scene luma falls (plus manual gain scaling)
        let luma_ratio = self.spec.luma_ref / scene_luma.max(0.035);
        let iso = (self.spec.iso_base * luma_ratio.powf(1.35) * manual_iso_mult)
            .clamp(self.spec.iso_base, self.spec.iso_max);
        self.last_iso = iso;
        let iso_scale = iso / 100.0;

        self.frame_counter = self.frame_counter.wrapping_add(1);
        let frame_seed = self
            .entropy_salt
            .wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ monotonic_ns()
            ^ self.frame_counter.wrapping_mul(0xBF58_476D_1CE4_E5B9);

        let w = self.width as usize;
        let row_floats = w * 3;
        let prnu = &self.prnu;
        let dsnu = &self.dsnu;
        let shot_k = self.spec.shot_noise_k * iso_scale;
        let read_sigma = self.spec.read_noise_k * iso_scale.sqrt();
        let pedestal = self.spec.black_pedestal;

        out_f32
            .par_chunks_mut(row_floats)
            .enumerate()
            .for_each(|(y, out_row)| {
                let src_row = &src_rgb[y * row_floats..(y + 1) * row_floats];
                let fpn_base = y * w;
                let mut rng = splitmix64(frame_seed ^ ((y as u64).wrapping_mul(0x94D0_49BB_1331_11EB)));
                for x in 0..w {
                    let g_prnu = prnu[fpn_base + x];
                    let d_dsnu = dsnu[fpn_base + x];
                    let base = x * 3;

                    // Shared mild luma photon fluctuation + independent channel noise
                    let shared = fast_approx_normal(&mut rng) * 0.35;
                    for c in 0..3 {
                        let sig = (src_row[base + c] as f32) * (1.0 / 255.0);
                        let mut v = sig * g_prnu + d_dsnu + pedestal;
                        let sigma_shot = (shot_k * sig.max(0.005)).sqrt();
                        let n_ch = fast_approx_normal(&mut rng);
                        v += (n_ch * 0.85 + shared) * (sigma_shot + read_sigma);
                        out_row[base + c] = v.clamp(0.0, 1.35);
                    }
                }
            });
    }
}

#[allow(dead_code)]
#[inline]
fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

/// Fast zero-transcendental approximate standard normal N(0, 1) via Bates/sum-of-4-uniforms.
#[allow(dead_code)]
#[inline]
fn fast_approx_normal(state: &mut u64) -> f32 {
    let r = splitmix64(*state);
    *state = r;
    let a = (r & 0xFFFF) as i32;
    let b = ((r >> 16) & 0xFFFF) as i32;
    let c = ((r >> 32) & 0xFFFF) as i32;
    let d = ((r >> 48) & 0xFFFF) as i32;
    // Sum of 4 uniforms in [0, 65535]: mean = 131070, std = 37837.5
    ((a + b + c + d) - 131070) as f32 * (1.0 / 37837.5)
}

fn box_muller(rng: &mut ChaCha20Rng) -> f32 {
    let u1 = ((rng.next_u32() as f64) + 1.0) / (u32::MAX as f64 + 2.0);
    let u2 = (rng.next_u32() as f64) / (u32::MAX as f64 + 1.0);
    ((-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()) as f32
}

fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as u64)
        .wrapping_mul(1_000_000_000)
        .wrapping_add(ts.tv_nsec as u64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::DeviceProfile;

    #[test]
    fn fpn_persists_deterministically_and_iso_rises_in_low_light() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let prof = DeviceProfile::load(&root.join("profiles/logitech_c920.json")).unwrap();
        let tmp_root = std::env::temp_dir().join(format!("vcam_fpn_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp_root);

        let mut s1 = SensorModel::load_or_create(&tmp_root, &prof).unwrap();
        assert!(s1.fpn_path.is_file());
        let s2 = SensorModel::load_or_create(&tmp_root, &prof).unwrap();
        assert_eq!(s1.prnu, s2.prnu);
        assert_eq!(s1.dsnu, s2.dsnu);

        let n = (prof.native_mode.width * prof.native_mode.height * 3) as usize;
        let bright = vec![180u8; n];
        let dark = vec![20u8; n];
        let mut out = Vec::new();

        s1.process(&bright, 1.0, &mut out);
        let iso_bright = s1.last_iso;
        s1.process(&dark, 1.0, &mut out);
        let iso_dark = s1.last_iso;
        assert!(iso_dark > iso_bright * 2.0, "expected ISO to rise sharply in dark scene: bright={iso_bright}, dark={iso_dark}");

        let _ = fs::remove_dir_all(&tmp_root);
    }
}
