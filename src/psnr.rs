//! Pure-Rust raw capture and per-frame PSNR analyzer used by tools/diff.sh and tools/ident.sh
//! (zero Python on any verification or capture path).

use crate::pipeline::source::yuyv_to_rgb24;
use crate::profile::{str_to_fourcc, FOURCC_MJPG};
use std::fs::File;
use std::io::{Read, Write};
use std::path::Path;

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

pub fn capture_raw_frames(
    dev_path: &Path,
    out_path: &Path,
    num_frames: usize,
    width: u32,
    height: u32,
    format_str: &str,
) -> Result<(), String> {
    let fourcc = str_to_fourcc(format_str).ok_or_else(|| format!("unknown format '{format_str}'"))?;
    let cpath = std::ffi::CString::new(dev_path.to_string_lossy().as_bytes())
        .map_err(|_| "invalid device path")?;
    let mut ctx: CapCtx = unsafe { std::mem::zeroed() };
    let rc = unsafe { vcam_v4l2_cap_open(&mut ctx, cpath.as_ptr(), fourcc, width, height, 30) };
    if rc < 0 {
        return Err(format!(
            "capture open {} ({}x{} {}) failed (errno {})",
            dev_path.display(),
            width,
            height,
            format_str,
            -rc
        ));
    }

    let mut out_file =
        File::create(out_path).map_err(|e| format!("create {}: {e}", out_path.display()))?;
    let mut raw = vec![0u8; (ctx.width * ctx.height * 3).max(2_097_152) as usize];
    let mut rgb = vec![0u8; (ctx.width * ctx.height * 3) as usize];

    let mut captured = 0usize;
    let mut attempts = 0usize;
    while captured < num_frames && attempts < num_frames * 6 + 60 {
        attempts += 1;
        let mut len = 0u32;
        let r = unsafe {
            vcam_v4l2_cap_read(&mut ctx, raw.as_mut_ptr(), raw.len() as u32, &mut len, 500)
        };
        if r < 0 || len == 0 {
            continue;
        }
        if ctx.pixfmt == FOURCC_MJPG {
            let mut dec = jpeg_decoder::Decoder::new(&raw[..len as usize]);
            match dec.decode() {
                Ok(decoded) if decoded.len() == rgb.len() => {
                    out_file
                        .write_all(&decoded)
                        .map_err(|e| format!("write frame: {e}"))?;
                    captured += 1;
                }
                _ => continue,
            }
        } else {
            yuyv_to_rgb24(&raw[..len as usize], ctx.width, ctx.height, &mut rgb);
            out_file
                .write_all(&rgb)
                .map_err(|e| format!("write frame: {e}"))?;
            captured += 1;
        }
    }

    unsafe { vcam_v4l2_cap_close(&mut ctx) };
    if captured < num_frames {
        return Err(format!(
            "only captured {captured}/{num_frames} frames from {}",
            dev_path.display()
        ));
    }
    eprintln!(
        "[vcam:capture] captured {} frames ({}x{} {}) -> {}",
        captured,
        ctx.width,
        ctx.height,
        format_str,
        out_path.display()
    );
    Ok(())
}

pub fn frame_mse_psnr(a: &[u8], b: &[u8]) -> (f64, f64) {
    let n = a.len().min(b.len());
    if n == 0 {
        return (0.0, f64::INFINITY);
    }
    let mut sq_sum = 0u64;
    for i in 0..n {
        let d = a[i] as i32 - b[i] as i32;
        sq_sum += (d * d) as u64;
    }
    let mse = sq_sum as f64 / n as f64;
    if mse <= 0.0 {
        (0.0, f64::INFINITY)
    } else {
        (mse, 10.0 * ((255.0 * 255.0) / mse).log10())
    }
}

pub fn compare_runs_psnr(run1_path: &Path, run2_path: &Path, width: u32, height: u32) -> Result<bool, String> {
    let frame_bytes = (width * height * 3) as usize;
    let mut f1 = File::open(run1_path).map_err(|e| format!("open {}: {e}", run1_path.display()))?;
    let mut f2 = File::open(run2_path).map_err(|e| format!("open {}: {e}", run2_path.display()))?;

    let mut b1 = Vec::new();
    let mut b2 = Vec::new();
    f1.read_to_end(&mut b1).map_err(|e| e.to_string())?;
    f2.read_to_end(&mut b2).map_err(|e| e.to_string())?;

    let n1 = b1.len() / frame_bytes;
    let n2 = b2.len() / frame_bytes;
    let n = n1.min(n2);
    if n < 2 {
        return Err(format!("insufficient frames for PSNR comparison (n1={n1}, n2={n2})"));
    }

    println!("frame\tcross_psnr_db\trun1_consec_psnr_db\trun2_consec_psnr_db");
    let mut identical_consec = 0usize;
    let mut identical_cross = 0usize;
    let mut cross_sum = 0.0f64;
    let mut consec1_sum = 0.0f64;
    let mut consec2_sum = 0.0f64;

    for i in 0..n {
        let cur1 = &b1[i * frame_bytes..(i + 1) * frame_bytes];
        let cur2 = &b2[i * frame_bytes..(i + 1) * frame_bytes];
        let (_, cross_psnr) = frame_mse_psnr(cur1, cur2);
        if cross_psnr.is_infinite() {
            identical_cross += 1;
        } else {
            cross_sum += cross_psnr;
        }

        let (c1_str, c2_str) = if i > 0 {
            let prev1 = &b1[(i - 1) * frame_bytes..i * frame_bytes];
            let prev2 = &b2[(i - 1) * frame_bytes..i * frame_bytes];
            let (_, p1) = frame_mse_psnr(prev1, cur1);
            let (_, p2) = frame_mse_psnr(prev2, cur2);
            if p1.is_infinite() {
                identical_consec += 1;
            } else {
                consec1_sum += p1;
            }
            if p2.is_infinite() {
                identical_consec += 1;
            } else {
                consec2_sum += p2;
            }
            (format!("{p1:.2}"), format!("{p2:.2}"))
        } else {
            ("-".to_string(), "-".to_string())
        };

        println!("{i:04}\t{cross_psnr:.2}\t\t{c1_str}\t\t\t{c2_str}");
    }

    let mean_cross = cross_sum / (n - identical_cross).max(1) as f64;
    let pairs = (n - 1).max(1) as f64;
    println!(
        "SUMMARY frames={} mean_cross_psnr_db={:.2} mean_consec1_psnr_db={:.2} mean_consec2_psnr_db={:.2} identical_cross={} identical_consecutive={}",
        n,
        mean_cross,
        consec1_sum / pairs,
        consec2_sum / pairs,
        identical_cross,
        identical_consec
    );

    Ok(identical_consec == 0 && identical_cross == 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn psnr_math_is_accurate() {
        let a = vec![100u8; 300];
        let b = vec![100u8; 300];
        let (mse0, psnr0) = frame_mse_psnr(&a, &b);
        assert_eq!(mse0, 0.0);
        assert!(psnr0.is_infinite());

        let c = vec![110u8; 300];
        let (mse1, psnr1) = frame_mse_psnr(&a, &c);
        assert!((mse1 - 100.0).abs() < 1e-6);
        assert!((psnr1 - 28.1308).abs() < 0.01);
    }
}
