//! Stage 5: Pacer
//! Drives output strictly from CLOCK_MONOTONIC at the negotiated target frame rate with:
//! - +-2% bounded jitter (from profile)
//! - 0.3% frame-drop probability (from profile)
//! - accurate CLOCK_MONOTONIC V4L2 buffer timestamps
//! Never emits on a fixed source-file cadence.

use crate::profile::PacerSpec;
use rand::RngCore;

#[derive(Debug, Clone, Copy)]
pub struct PacerTick {
    pub emit: bool,
    pub ts_sec: i64,
    pub ts_usec: i64,
    pub elapsed_sec: f64,
    pub dt_sec: f32,
}

pub struct Pacer {
    spec: PacerSpec,
    target_fps: f64,
    start_ns: i64,
    next_nominal_ns: i64,
    last_emit_ns: i64,
    rng_state: u64,
    pub total_ticks: u64,
    pub dropped_frames: u64,
}

impl Pacer {
    pub fn new(target_fps: u32, spec: PacerSpec) -> Self {
        let now = clock_monotonic_ns();
        let mut os_rng = rand::rngs::OsRng;
        let fps = (target_fps.max(1)) as f64;
        Self {
            spec,
            target_fps: fps,
            start_ns: now,
            next_nominal_ns: now,
            last_emit_ns: now,
            rng_state: os_rng.next_u64() ^ (now as u64),
            total_ticks: 0,
            dropped_frames: 0,
        }
    }

    pub fn set_target_fps(&mut self, fps: u32) {
        self.target_fps = (fps.max(1)) as f64;
        let now = clock_monotonic_ns();
        self.next_nominal_ns = now;
    }

    #[allow(dead_code)]
    pub fn target_fps(&self) -> f64 {
        self.target_fps
    }

    /// Computes the jittered sleep deadline for the next tick and sleeps via
    /// `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)`.
    pub fn wait_next(&mut self, fps_scale: f32) -> PacerTick {
        let eff_fps = (self.target_fps * (fps_scale as f64).clamp(0.5, 1.0)).max(1.0);
        let period_ns = (1_000_000_000.0 / eff_fps).round() as i64;

        self.next_nominal_ns += period_ns;
        let now = clock_monotonic_ns();
        // If we fell behind by more than 2 frames (e.g., mode switch), re-anchor cleanly.
        if self.next_nominal_ns < now - 2 * period_ns {
            self.next_nominal_ns = now + period_ns / 2;
        }

        // +-jitter_fraction (e.g., +-2%) bounded per-frame jitter
        let u = self.next_f64_signed(); // [-1.0, +1.0]
        let jitter_ns = (u * (self.spec.jitter_fraction as f64) * (period_ns as f64)).round() as i64;
        let deadline_ns = (self.next_nominal_ns + jitter_ns).max(now);

        sleep_until_monotonic(deadline_ns);

        let actual_ns = clock_monotonic_ns();
        self.total_ticks += 1;

        // 0.3% frame-drop probability (simulated USB isochronous transfer drop)
        let drop_roll = self.next_f64_unit();
        let emit = drop_roll >= (self.spec.drop_probability as f64);
        if !emit {
            self.dropped_frames += 1;
        }

        let dt_ns = (actual_ns - self.last_emit_ns).max(1_000_000);
        self.last_emit_ns = actual_ns;

        PacerTick {
            emit,
            ts_sec: actual_ns / 1_000_000_000,
            ts_usec: (actual_ns % 1_000_000_000) / 1_000,
            elapsed_sec: (actual_ns - self.start_ns) as f64 / 1_000_000_000.0,
            dt_sec: dt_ns as f32 / 1_000_000_000.0,
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.rng_state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^= x >> 31;
        self.rng_state = x;
        x
    }

    fn next_f64_unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64))
    }

    fn next_f64_signed(&mut self) -> f64 {
        self.next_f64_unit() * 2.0 - 1.0
    }
}

pub fn clock_monotonic_ns() -> i64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as i64) * 1_000_000_000 + (ts.tv_nsec as i64)
}

fn sleep_until_monotonic(target_ns: i64) {
    let req = libc::timespec {
        tv_sec: (target_ns / 1_000_000_000) as libc::time_t,
        tv_nsec: (target_ns % 1_000_000_000) as libc::c_long,
    };
    loop {
        let rc = unsafe {
            libc::clock_nanosleep(
                libc::CLOCK_MONOTONIC,
                libc::TIMER_ABSTIME,
                &req,
                std::ptr::null_mut(),
            )
        };
        if rc != libc::EINTR {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pacer_jitter_and_drop_statistics_within_expected_band() {
        let spec = PacerSpec {
            jitter_fraction: 0.02,
            drop_probability: 0.003,
        };
        let mut p = Pacer::new(30, spec);
        // Simulate 10000 drop rolls directly via RNG helper
        let mut drops = 0usize;
        let n = 10_000usize;
        for _ in 0..n {
            if p.next_f64_unit() < 0.003 {
                drops += 1;
            }
            let s = p.next_f64_signed();
            assert!((-1.0..=1.0).contains(&s));
        }
        // Binomial mean=30, std=~5.5 -> expect 10..65 drops out of 10,000
        assert!((10..=65).contains(&drops), "unexpected drop count: {drops}");
    }
}
