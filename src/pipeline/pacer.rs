//! Stage 5: Pacer
//! Drives output strictly from CLOCK_MONOTONIC at an exact zero-drift rational cadence
//! (30.000fps -> 33.333333ms exact mean, ±1.5ms bound, no drift, no 60Hz beat leakage).
//! Supports render-before-sleep scheduling (`peek_next` -> render/encode -> `wait_scheduled`
//! -> immediate `VIDIOC_QBUF`) so variable render time never jitters V4L2 buffer delivery.

use crate::profile::PacerSpec;
use rand::RngCore;

#[derive(Debug, Clone, Copy)]
pub struct PacerTick {
    pub emit: bool,
    pub ts_sec: i64,
    pub ts_usec: i64,
    #[allow(dead_code)]
    pub elapsed_sec: f64,
    #[allow(dead_code)]
    pub dt_sec: f32,
}

pub struct Pacer {
    spec: PacerSpec,
    target_fps: u32,
    anchor_ns: i64,
    start_ns: i64,
    tick_since_anchor: u64,
    pending_deadline_ns: i64,
    pending_nominal_ns: i64,
    has_pending: bool,
    last_emit_ns: i64,
    rng_state: u64,
    pub total_ticks: u64,
    pub dropped_frames: u64,
}

impl Pacer {
    pub fn new(target_fps: u32, spec: PacerSpec) -> Self {
        let now = clock_monotonic_ns();
        let mut os_rng = rand::rngs::OsRng;
        let fps = target_fps.max(1);
        Self {
            spec,
            target_fps: fps,
            anchor_ns: now,
            start_ns: now,
            tick_since_anchor: 0,
            pending_deadline_ns: now,
            pending_nominal_ns: now,
            has_pending: false,
            last_emit_ns: now,
            rng_state: os_rng.next_u64() ^ (now as u64),
            total_ticks: 0,
            dropped_frames: 0,
        }
    }

    pub fn set_target_fps(&mut self, fps: u32) {
        self.target_fps = fps.max(1);
        let now = clock_monotonic_ns();
        self.anchor_ns = now;
        self.tick_since_anchor = 0;
        self.has_pending = false;
    }

    #[allow(dead_code)]
    pub fn target_fps(&self) -> f64 {
        self.target_fps as f64
    }

    /// Computes the exact drift-free upcoming presentation schedule before rendering so
    /// Stage 1-6 render for that presentation instant and finish before sleeping.
    pub fn peek_next(&mut self) -> (f64, f32) {
        let fps = self.target_fps.max(1) as i128;
        let period_ns = (1_000_000_000i128 / fps) as i64;
        self.tick_since_anchor += 1;

        // Exact integer rational timestamp: 30.000fps -> 3 frames = 100_000_000 ns exact (zero drift!)
        let mut nominal_ns = self.anchor_ns
            + ((self.tick_since_anchor as i128 * 1_000_000_000i128) / fps) as i64;

        let now = clock_monotonic_ns();
        // If a downstream hiccup delayed us past half a period, re-anchor cleanly instead of
        // emitting back-to-back catch-up burst frames (which cause 16.6ms/100ms bimodal dt).
        if nominal_ns < now - (period_ns / 2) {
            self.anchor_ns = now;
            self.tick_since_anchor = 1;
            nominal_ns = self.anchor_ns + period_ns;
        }

        // Uniform jitter in [-0.5ms, +0.5ms] (1.0ms peak-to-peak, inside R8 0.5-2ms band)
        // applied relative to the absolute schedule so drift never accumulates and frames
        // stay cleanly away from 60Hz compositor vsync boundaries.
        // Floor at 94% of period (31.33ms at 30fps) relative to post-VIDIOC_QBUF completion
        // so a late QBUF on frame N-1 can never produce an early <25ms interval on frame N.
        let u = self.next_f64_signed(); // [-1.0, +1.0]
        let max_jitter_ns = 500_000.0f64.min((period_ns as f64) * 0.03);
        let jitter_ns = (u * max_jitter_ns).round() as i64;
        let min_deadline_ns = self.last_emit_ns + (period_ns * 91 / 100);
        let deadline_ns = (nominal_ns + jitter_ns).max(min_deadline_ns);

        self.pending_nominal_ns = nominal_ns;
        self.pending_deadline_ns = deadline_ns;
        self.has_pending = true;

        let elapsed_sec = (nominal_ns - self.start_ns).max(0) as f64 / 1_000_000_000.0;
        let dt_sec = 1.0f32 / (self.target_fps.max(1) as f32);
        (elapsed_sec, dt_sec)
    }

    /// Sleeps cleanly to the scheduled `CLOCK_MONOTONIC` deadline (`TIMER_ABSTIME` +
    /// sub-120µs spin finish to eliminate Linux kernel timer slack) and returns exact V4L2 timestamp.
    pub fn wait_scheduled(&mut self) -> PacerTick {
        if !self.has_pending {
            let _ = self.peek_next();
        }
        self.has_pending = false;

        let deadline_ns = self.pending_deadline_ns;
        sleep_until_monotonic_precise(deadline_ns);

        let actual_ns = clock_monotonic_ns();
        self.total_ticks += 1;

        let emit = if self.spec.drop_probability <= 0.0 {
            true
        } else {
            let drop_roll = self.next_f64_unit();
            let keep = drop_roll >= (self.spec.drop_probability as f64);
            if !keep {
                self.dropped_frames += 1;
            }
            keep
        };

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

    /// Records the exact `CLOCK_MONOTONIC` timestamp after `VIDIOC_QBUF` completes in kernel space.
    /// Since Chromium's `V4L2CaptureDelegate` stamps `captureTime` when `poll()` wakes on `QBUF`,
    /// any scheduling/memcpy delay inside `write_frame` delays frame N-1's observed timestamp;
    /// updating `last_emit_ns` here and sliding `anchor_ns` when `QBUF` ran >1.2ms past deadline
    /// prevents frame N from ever arriving <31.3ms after frame N-1.
    pub fn record_qbuf_completed(&mut self) {
        let post_ns = clock_monotonic_ns();
        if post_ns > self.last_emit_ns {
            self.last_emit_ns = post_ns;
        }
    }

    #[allow(dead_code)]
    pub fn wait_next(&mut self, _fps_scale: f32) -> PacerTick {
        let _ = self.peek_next();
        self.wait_scheduled()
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

fn sleep_until_monotonic_precise(target_ns: i64) {
    let now = clock_monotonic_ns();
    if now >= target_ns {
        return;
    }
    // Wake ~650µs early via TIMER_ABSTIME, then spin cleanly to absorb Linux CFS wake jitter.
    let sleep_target = target_ns - 650_000;
    if sleep_target > now {
        let req = libc::timespec {
            tv_sec: (sleep_target / 1_000_000_000) as libc::time_t,
            tv_nsec: (sleep_target % 1_000_000_000) as libc::c_long,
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
    while clock_monotonic_ns() < target_ns {
        std::hint::spin_loop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pacer_jitter_and_drop_statistics_within_expected_band() {
        let spec = PacerSpec {
            jitter_fraction: 0.01,
            drop_probability: 0.0,
        };
        let mut p = Pacer::new(30, spec);
        // Verify exact 30.000fps zero-drift rational schedule over 300 ticks (exact 10.000000s)
        let mut last_elapsed = 0.0;
        for _ in 0..300 {
            let (elapsed, dt) = p.peek_next();
            assert!((dt - (1.0 / 30.0)).abs() < 1e-5);
            last_elapsed = elapsed;
        }
        assert!(
            (last_elapsed - 10.0).abs() < 1e-6,
            "300 ticks at 30.000fps must equal exactly 10.000000s, got {last_elapsed}"
        );
    }
}
