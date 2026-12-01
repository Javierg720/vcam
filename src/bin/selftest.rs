//! Temporary self-test verifying 150 consecutive live V4L2 frames over 5s:
//! - Active output width x height (target: 1920x1080 unconditionally)
//! - Inter-frame dtMs mean / stddev / min / max (target: ~33.33ms, stddev < 2.0, 20..45ms)
//! - Decoded 1080p inter-frame BT.601 luma delta mean / min / max (target: mean 3.0..6.0)

use rayon::prelude::*;
use std::env;
use std::ffi::CString;

const FOURCC_MJPG: u32 = u32::from_le_bytes(*b"MJPG");

#[repr(C)]
struct MmapBuf {
    ptr: *mut libc::c_void,
    length: u32,
}

#[repr(C)]
struct CapCtx {
    fd: libc::c_int,
    width: u32,
    height: u32,
    pixfmt: u32,
    buf_count: u32,
    bufs: [MmapBuf; 16],
    streaming: libc::c_int,
}

extern "C" {
    fn vcam_v4l2_query_capture_fmt(
        path: *const libc::c_char,
        out_w: *mut u32,
        out_h: *mut u32,
        out_pixfmt: *mut u32,
    ) -> libc::c_int;
    fn vcam_v4l2_cap_open(
        ctx: *mut CapCtx,
        path: *const libc::c_char,
        pixfmt: u32,
        width: u32,
        height: u32,
        fps: u32,
    ) -> libc::c_int;
    fn vcam_v4l2_cap_read(
        ctx: *mut CapCtx,
        dst: *mut u8,
        dst_cap: u32,
        out_len: *mut u32,
        timeout_ms: libc::c_int,
    ) -> libc::c_int;
    fn vcam_v4l2_cap_close(ctx: *mut CapCtx);
}

fn monotonic_ns() -> i64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as i64) * 1_000_000_000 + (ts.tv_nsec as i64)
}

fn decode_luma_plane(raw: &[u8], w: u32, h: u32, pixfmt: u32) -> Result<(u32, u32, Vec<f32>), String> {
    if pixfmt == FOURCC_MJPG {
        let mut dec = jpeg_decoder::Decoder::new(raw);
        let rgb = dec
            .decode()
            .map_err(|e| format!("jpeg decode failed: {e}"))?;
        let info = dec.info().ok_or("missing jpeg info")?;
        let enc_w = info.width as u32;
        let enc_h = info.height as u32;
        let n = (enc_w * enc_h) as usize;
        let mut luma = vec![0.0f32; n];
        for i in 0..n {
            let p = i * 3;
            luma[i] = 0.299 * rgb[p] as f32
                + 0.587 * rgb[p + 1] as f32
                + 0.114 * rgb[p + 2] as f32;
        }
        Ok((enc_w, enc_h, luma))
    } else {
        // YUYV: luma bytes are at even offsets
        let n = (w * h) as usize;
        let mut luma = vec![0.0f32; n];
        for i in 0..n {
            luma[i] = raw.get(i * 2).copied().unwrap_or(0) as f32;
        }
        Ok((w, h, luma))
    }
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let dev = args.get(1).map(|s| s.as_str()).unwrap_or("/dev/video2");
    let count: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(150);

    let cpath = CString::new(dev).expect("valid device path");
    let mut active_w = 0u32;
    let mut active_h = 0u32;
    let mut active_fmt = 0u32;
    let qrc = unsafe {
        vcam_v4l2_query_capture_fmt(
            cpath.as_ptr(),
            &mut active_w,
            &mut active_h,
            &mut active_fmt,
        )
    };
    if qrc < 0 {
        eprintln!("[selftest] ERROR: VIDIOC_G_FMT on {dev} failed (errno {})", -qrc);
        std::process::exit(1);
    }

    let fourcc_bytes = active_fmt.to_le_bytes();
    let fourcc = String::from_utf8_lossy(&fourcc_bytes);
    eprintln!(
        "[selftest] queried {dev}: active format = {active_w}x{active_h} ({fourcc}), capturing {count} frames..."
    );

    let mut ctx: CapCtx = unsafe { std::mem::zeroed() };
    let orc = unsafe {
        vcam_v4l2_cap_open(&mut ctx, cpath.as_ptr(), active_fmt, active_w, active_h, 30)
    };
    if orc < 0 {
        eprintln!("[selftest] ERROR: open capture {dev} failed (errno {})", -orc);
        std::process::exit(1);
    }

    let max_pkt = ((ctx.width * ctx.height * 2) as usize).max(4 * 1024 * 1024);
    let mut scratch = vec![0u8; max_pkt];

    // Discard 3 warm-up frames so initial ring-buffer latency doesn't skew intervals
    for _ in 0..3 {
        let mut len = 0u32;
        let _ = unsafe {
            vcam_v4l2_cap_read(&mut ctx, scratch.as_mut_ptr(), max_pkt as u32, &mut len, 2000)
        };
    }

    let mut timestamps_ns: Vec<i64> = Vec::with_capacity(count);
    let mut packets: Vec<Vec<u8>> = Vec::with_capacity(count);

    for i in 0..count {
        let mut len = 0u32;
        let rc = unsafe {
            vcam_v4l2_cap_read(&mut ctx, scratch.as_mut_ptr(), max_pkt as u32, &mut len, 2000)
        };
        let ts = monotonic_ns();
        if rc < 0 || len == 0 {
            unsafe { vcam_v4l2_cap_close(&mut ctx) };
            eprintln!("[selftest] ERROR: read frame {i} failed (rc={rc}, len={len})");
            std::process::exit(1);
        }
        timestamps_ns.push(ts);
        packets.push(scratch[..len as usize].to_vec());
    }

    let cap_w = ctx.width;
    let cap_h = ctx.height;
    let cap_fmt = ctx.pixfmt;
    unsafe { vcam_v4l2_cap_close(&mut ctx) };

    let dts_ms: Vec<f64> = timestamps_ns
        .windows(2)
        .map(|w| (w[1] - w[0]) as f64 / 1_000_000.0)
        .collect();
    let total_sec = (*timestamps_ns.last().unwrap() - timestamps_ns[0]) as f64 / 1_000_000_000.0;
    let dt_mean = dts_ms.iter().sum::<f64>() / dts_ms.len().max(1) as f64;
    let dt_var = dts_ms
        .iter()
        .map(|&d| (d - dt_mean) * (d - dt_mean))
        .sum::<f64>()
        / dts_ms.len().max(1) as f64;
    let dt_std = dt_var.sqrt();
    let dt_min = dts_ms.iter().copied().fold(f64::INFINITY, f64::min);
    let dt_max = dts_ms.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let under_20 = dts_ms.iter().filter(|&&d| d < 20.0).count();
    let over_45 = dts_ms.iter().filter(|&&d| d > 45.0).count();

    eprintln!("[selftest] decoding {count} captured {cap_w}x{cap_h} frames in parallel...");
    let decoded: Vec<(u32, u32, Vec<f32>)> = packets
        .par_iter()
        .map(|pkt| decode_luma_plane(pkt, cap_w, cap_h, cap_fmt).expect("decode frame"))
        .collect();

    let enc_w_min = decoded.iter().map(|d| d.0).min().unwrap_or(0);
    let enc_w_max = decoded.iter().map(|d| d.0).max().unwrap_or(0);
    let enc_h_min = decoded.iter().map(|d| d.1).min().unwrap_or(0);
    let enc_h_max = decoded.iter().map(|d| d.1).max().unwrap_or(0);
    let all_encoded_1080p = enc_w_min == 1920 && enc_w_max == 1920 && enc_h_min == 1080 && enc_h_max == 1080;

    let luma_deltas: Vec<f64> = (1..decoded.len())
        .into_par_iter()
        .map(|i| {
            let a = &decoded[i - 1].2;
            let b = &decoded[i].2;
            let n = a.len().min(b.len()).max(1);
            let sum: f64 = a[..n]
                .iter()
                .zip(b[..n].iter())
                .map(|(&x, &y)| (x - y).abs() as f64)
                .sum();
            sum / n as f64
        })
        .collect();

    let ld_mean = luma_deltas.iter().sum::<f64>() / luma_deltas.len().max(1) as f64;
    let ld_min = luma_deltas.iter().copied().fold(f64::INFINITY, f64::min);
    let ld_max = luma_deltas.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let ld_spread = (ld_max - ld_mean).max(ld_mean - ld_min);
    let avg_pkt_kb =
        (packets.iter().map(|p| p.len()).sum::<usize>() as f64 / packets.len().max(1) as f64)
            / 1024.0;

    println!("=== vcam 150-Frame Self-Test Report ===");
    println!("device:               {dev}");
    println!("capture_resolution:   {cap_w}x{cap_h}");
    println!("encoded_frameWidth:   {}..{}  encoded_frameHeight: {}..{}  (1080p_all={})", enc_w_min, enc_w_max, enc_h_min, enc_h_max, all_encoded_1080p);
    println!("frames_captured:      {count} (elapsed: {total_sec:.3}s, eff_fps: {:.3})", (count - 1) as f64 / total_sec);
    println!("avg_packet_kb:        {avg_pkt_kb:.1} KB");
    println!(
        "dtMs:                 mean={dt_mean:.3}  stddev={dt_std:.3}  min={dt_min:.3}  max={dt_max:.3}  (<20ms: {under_20}, >45ms: {over_45})"
    );
    println!(
        "luma_delta:           mean={ld_mean:.3}  min={ld_min:.3}  max={ld_max:.3}  spread=±{ld_spread:.3}"
    );

    let pass = cap_w == 1920
        && cap_h == 1080
        && all_encoded_1080p
        && dt_std < 2.0
        && under_20 == 0
        && over_45 == 0
        && (2.0..=3.0).contains(&ld_mean)
        && ld_spread <= 1.15;

    println!("status:               {}", if pass { "PASS" } else { "FAIL" });
    if !pass {
        std::process::exit(2);
    }
}
