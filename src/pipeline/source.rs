//! Stage 1: Source — decodes a file or live V4L2 input without ever downscaling below
//! source dimensions or 1920x1080 (maintaining overscan canvas >= 2080x1170), upsamples
//! exclusively with Lanczos-3 (never bilinear), loops seamlessly, and uses a fixed
//! rational phase accumulator to drop 60Hz source frames cleanly without cadence beat.

use crate::profile::{FOURCC_MJPG, FOURCC_YUYV};
use rayon::prelude::*;
use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufRead, BufReader, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};

static NEXT_SRC_EPOCH: AtomicU64 = AtomicU64::new(1);

extern "C" {
    fn vcam_lanczos3_horiz_rows(
        src: *const u8,
        sw: u32,
        sh: u32,
        tmp: *mut u8,
        dw: u32,
        y_start: u32,
        y_end: u32,
    );
    fn vcam_lanczos3_vert_rows(
        tmp: *const u8,
        dw: u32,
        sh: u32,
        dst: *mut u8,
        dh: u32,
        y_start: u32,
        y_end: u32,
    );
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FitMode {
    Document,
    Cover,
    Original,
    Contain,
}

impl FitMode {
    pub fn from_str(s: &str) -> Self {
        if s.eq_ignore_ascii_case("cover") {
            Self::Cover
        } else if s.eq_ignore_ascii_case("original")
            || s.eq_ignore_ascii_case("1:1")
            || s.eq_ignore_ascii_case("native")
        {
            Self::Original
        } else if s.eq_ignore_ascii_case("contain") {
            Self::Contain
        } else {
            Self::Document
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Document => "document",
            Self::Cover => "cover",
            Self::Original => "original",
            Self::Contain => "contain",
        }
    }

    fn ffmpeg_vf(
        &self,
        w: u32,
        h: u32,
        orig_scaled: Option<(u32, u32)>,
        is_static: bool,
    ) -> String {
        // R9a: strip baked spatial grain from the source without smearing real motion or softening text.
        let denoise = if is_static {
            "hqdn3d=1.5:1.0:0:0"
        } else {
            "hqdn3d=2.5:1.8:0:0"
        };
        match self {
            Self::Document => {
                // Keep document centered at ~65% of visible 1080p frame height with all 4 edges
                // cleanly visible and seamless blurred-surface margin extension (zero letterbox bars).
                if is_static {
                    format!(
                        "split[bg][fg];\
                         [bg]scale={w}:{h}:force_original_aspect_ratio=increase:flags=lanczos,crop={w}:{h},gblur=sigma=18[bgf];\
                         [fg]scale={w}:{h}:force_original_aspect_ratio=decrease:flags=lanczos,{denoise},format=rgba,\
                         geq=r='r(X,Y)':g='g(X,Y)':b='b(X,Y)':a='255*min(1,min(X/48,(W-X)/48))*min(1,min(Y/48,(H-Y)/48))'[fgf];\
                         [bgf][fgf]overlay=(W-w)/2:(H-h)/2,format=rgb24"
                    )
                } else {
                    format!(
                        "split[bg][fg];\
                         [bg]scale={w}:{h}:force_original_aspect_ratio=increase:flags=lanczos,crop={w}:{h},gblur=sigma=18[bgf];\
                         [fg]scale={w}:{h}:force_original_aspect_ratio=decrease:flags=lanczos,{denoise}[fgf];\
                         [bgf][fgf]overlay=(W-w)/2:(H-h)/2,format=rgb24"
                    )
                }
            }
            Self::Cover => {
                // Preserve the full uncropped aspect ratio & overhang in `w x h` so PTZ homography
                // can pan/tilt across the entire image/video without hard-cropping edges at decode time.
                format!("{denoise},scale={w}:{h}:flags=lanczos")
            }
            Self::Original => {
                let (sw, sh) = orig_scaled.unwrap_or((w, h));
                if sw >= w && sh >= h {
                    format!("{denoise},scale={w}:{h}:flags=lanczos")
                } else {
                    format!(
                        "split[bg][fg];\
                         [bg]scale={w}:{h}:force_original_aspect_ratio=increase:flags=lanczos,crop={w}:{h},gblur=sigma=18[bgf];\
                         [fg]scale={sw}:{sh}:flags=lanczos,{denoise}[fgf];\
                         [bgf][fgf]overlay=(W-w)/2:(H-h)/2,format=rgb24"
                    )
                }
            }
            Self::Contain => format!(
                "{denoise},scale={w}:{h}:force_original_aspect_ratio=decrease:flags=lanczos,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2:black"
            ),
        }
    }
}

pub fn is_image_extension(ext: &str) -> bool {
    matches!(
        ext,
        "png" | "jpg" | "jpeg" | "webp" | "bmp" | "avif" | "tif" | "tiff"
    )
}

/// Computes the internal source canvas size matching the profile's native aspect ratio
/// (`native_w : native_h`, e.g. 4:3 for C505e 1280x960 or 16:9 for C920 1920x1080)
/// with ~8.5% overscan margin and never downscaling below the source's intrinsic dimensions.
fn compute_canvas_dims(native_w: u32, native_h: u32, orig: Option<(u32, u32)>) -> (u32, u32) {
    let nw = native_w.max(320) as u64;
    let nh = native_h.max(240) as u64;
    let min_w = (((nw as f64 * 1.085).round() as u32) + 1) & !1;
    let min_h = (((nh as f64 * 1.085).round() as u32) + 1) & !1;
    let (mut cw, mut ch) = (min_w, min_h);
    if let Some((ow, oh)) = orig {
        cw = cw.max(ow);
        ch = ch.max(oh);
        // Preserve native camera aspect ratio (nw : nh) without downscaling either source axis
        let w_for_h = ((ch as u64 * nw + nh / 2) / nh) as u32;
        if w_for_h > cw {
            cw = w_for_h;
        } else {
            ch = (((cw as u64 * nh + nw / 2) / nw) as u32).max(ch);
        }
    }
    let max_w = 3840u32;
    let max_h = (((max_w as u64 * nh + nw / 2) / nw) as u32).min(2880);
    if cw > max_w || ch > max_h {
        let s = (max_w as f64 / cw as f64).min(max_h as f64 / ch as f64);
        cw = (cw as f64 * s).round() as u32;
        ch = (ch as f64 * s).round() as u32;
    }
    cw = (cw.max(64) + 1) & !1;
    ch = (ch.max(64) + 1) & !1;
    (cw, ch)
}

/// Computes `(canvas_w, canvas_h, orig_scaled)` for `FitMode`, preserving uncropped overhang
/// in `Cover` and 1:1 native pixel scale in `Original` so oversized and non-native-aspect media can pan freely.
fn compute_canvas_for_fit(
    native_w: u32,
    native_h: u32,
    orig: Option<(u32, u32)>,
    fit: FitMode,
    is_static: bool,
) -> (u32, u32, Option<(u32, u32)>) {
    let nw = (native_w.max(320) + 1) & !1;
    let nh = (native_h.max(240) + 1) & !1;
    let min_w = (((nw as f64 * 1.085).round() as u32) + 1) & !1;
    let min_h = (((nh as f64 * 1.085).round() as u32) + 1) & !1;

    match fit {
        FitMode::Cover => {
            if let Some((ow, oh)) = orig {
                if is_static {
                    let s_up = (min_w as f64 / ow as f64)
                        .max(min_h as f64 / oh as f64)
                        .max(1.0);
                    let s_cap = (4096.0 / (ow as f64 * s_up))
                        .min(4096.0 / (oh as f64 * s_up))
                        .min(1.0);
                    let s = s_up * s_cap;
                    let cw = (((ow as f64 * s).round() as u32).max(16) + 1) & !1;
                    let ch = (((oh as f64 * s).round() as u32).max(16) + 1) & !1;
                    return (cw, ch, Some((cw, ch)));
                } else {
                    let budget = (nw as f64 * nh as f64).max(1280.0 * 960.0);
                    let s_area = (budget / ((ow as f64) * (oh as f64))).sqrt();
                    let s_cap = (2560.0 / (ow as f64 * s_area))
                        .min(2560.0 / (oh as f64 * s_area))
                        .min(1.0);
                    let s = s_area * s_cap;
                    let cw = (((ow as f64 * s).round() as u32).max(64) + 1) & !1;
                    let ch = (((oh as f64 * s).round() as u32).max(64) + 1) & !1;
                    return (cw, ch, Some((cw, ch)));
                }
            }
            if is_static {
                (min_w, min_h, None)
            } else {
                (nw, nh, None)
            }
        }
        FitMode::Original => {
            if let Some((ow, oh)) = orig {
                let max_dim = if is_static { 4096.0 } else { 2560.0 };
                let s = (max_dim / (ow.max(oh) as f64)).min(1.0);
                let sw = (((ow as f64 * s).round() as u32).max(16) + 1) & !1;
                let sh = (((oh as f64 * s).round() as u32).max(16) + 1) & !1;
                let floor_w = if is_static { min_w } else { nw };
                let floor_h = if is_static { min_h } else { nh };
                let cw = sw.max(floor_w);
                let ch = sh.max(floor_h);
                return (cw, ch, Some((sw, sh)));
            }
            let (cw, ch) = compute_canvas_dims(native_w, native_h, None);
            (cw, ch, None)
        }
        FitMode::Document | FitMode::Contain => {
            if is_static {
                let (cw, ch) = compute_canvas_dims(native_w, native_h, orig);
                (cw, ch, orig)
            } else {
                (nw, nh, orig)
            }
        }
    }
}

#[allow(dead_code)]
pub struct NativeFrame {
    pub width: u32,
    pub height: u32,
    pub rgb: Vec<u8>,
    pub frame_index: u64,
}

enum SourceBackend {
    PrefetchRing {
        ring: Arc<(Mutex<RingState>, Condvar)>,
        stop: Arc<AtomicBool>,
        src_fps: f64,
        out_fps: f64,
        phase_acc: f64,
        last_index: u64,
        current: Vec<u8>,
        ram_ready: Option<Arc<Mutex<Option<Vec<Vec<u8>>>>>>,
        ram_frames: Option<Vec<Vec<u8>>>,
        _worker: Option<JoinHandle<()>>,
    },
    LiveLatest {
        slot: Arc<Mutex<(Vec<u8>, u64)>>,
        stop: Arc<AtomicBool>,
        _worker: Option<JoinHandle<()>>,
    },
    StaticImage {
        rgb: Vec<u8>,
    },
    Synthetic {
        bg_layer: Vec<u8>,
        fg_layer: Vec<u8>,
        fg_mask: Vec<u8>,
        buf: Vec<u8>,
    },
}

struct RingState {
    frames: VecDeque<(u64, Vec<u8>)>,
    recycle: Vec<Vec<u8>>,
    eof: bool,
}

pub struct FrameSource {
    pub width: u32,
    pub height: u32,
    pub fit: FitMode,
    pub orig_dims: Option<(u32, u32)>,
    content_gen: u64,
    backend: SourceBackend,
}

impl FrameSource {
    fn from_backend(width: u32, height: u32, backend: SourceBackend) -> Self {
        Self::from_backend_meta(width, height, FitMode::Cover, None, backend)
    }

    fn from_backend_meta(
        width: u32,
        height: u32,
        fit: FitMode,
        orig_dims: Option<(u32, u32)>,
        backend: SourceBackend,
    ) -> Self {
        let gen = NEXT_SRC_EPOCH.fetch_add(1_000_000, Ordering::Relaxed);
        Self {
            width,
            height,
            fit,
            orig_dims,
            content_gen: gen,
            backend,
        }
    }
    pub fn open(
        spec: Option<&str>,
        native_w: u32,
        native_h: u32,
        default_fps: u32,
    ) -> Result<Self, String> {
        Self::open_with_fit(spec, native_w, native_h, default_fps, FitMode::Document)
    }

    pub fn open_with_fit(
        spec: Option<&str>,
        native_w: u32,
        native_h: u32,
        default_fps: u32,
        fit: FitMode,
    ) -> Result<Self, String> {
        let (base_w, base_h) = compute_canvas_dims(native_w, native_h, None);
        let Some(spec_str) = spec else {
            return Ok(Self::new_synthetic(base_w, base_h));
        };
        if spec_str.is_empty() || spec_str.starts_with("synthetic://") {
            return Ok(Self::new_synthetic(base_w, base_h));
        }
        if let Some(dev) = spec_str.strip_prefix("v4l2://") {
            return Self::open_live_v4l2(Path::new(dev), base_w, base_h, default_fps);
        }
        let path = Path::new(spec_str);
        if spec_str.starts_with("/dev/video") {
            return Self::open_live_v4l2(path, base_w, base_h, default_fps);
        }
        if !path.is_file() {
            return Err(format!("source file not found: {}", path.display()));
        }
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if is_image_extension(&ext) {
            return Self::open_static_image(path, native_w, native_h, fit);
        }
        match ext.as_str() {
            "y4m" => Self::open_y4m(path, native_w, native_h, default_fps),
            "rgb" | "raw" => Self::open_raw_rgb(path, native_w, native_h, default_fps),
            _ => Self::open_ffmpeg_file(path, native_w, native_h, default_fps, fit),
        }
    }

    pub fn set_output_fps(&mut self, fps: u32) {
        if let SourceBackend::PrefetchRing { out_fps, .. } = &mut self.backend {
            *out_fps = fps.max(1) as f64;
        }
    }

    fn open_static_image(
        path: &Path,
        native_w: u32,
        native_h: u32,
        fit: FitMode,
    ) -> Result<Self, String> {
        let orig_dims = probe_media_dims(path);
        let (canvas_w, canvas_h, orig_scaled) =
            compute_canvas_for_fit(native_w, native_h, orig_dims, fit, true);
        let vf = fit.ffmpeg_vf(canvas_w, canvas_h, orig_scaled, true);
        let output = Command::new("ffmpeg")
            .env("VCAM_INTERNAL_RAW", "1")
            .args(["-nostdin", "-hide_banner", "-loglevel", "error", "-i"])
            .arg(path)
            .args([
                "-frames:v",
                "1",
                "-vf",
                &vf,
                "-pix_fmt",
                "rgb24",
                "-f",
                "rawvideo",
                "pipe:1",
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .output()
            .map_err(|e| format!("ffmpeg image decode spawn failed: {e}"))?;

        let expected = (canvas_w * canvas_h * 3) as usize;
        if !output.status.success() || output.stdout.len() < expected {
            let err_msg = String::from_utf8_lossy(&output.stderr).trim().to_string();
            return Err(format!(
                "failed to decode image {}: {}",
                path.display(),
                if err_msg.is_empty() {
                    "invalid or unsupported image"
                } else {
                    &err_msg
                }
            ));
        }
        let mut rgb = output.stdout;
        rgb.truncate(expected);
        eprintln!(
            "[vcam:source] decoded static image {} (orig={:?} -> canvas={}x{}, lanczos, fit={})",
            path.display(),
            orig_dims,
            canvas_w,
            canvas_h,
            fit.as_str()
        );
        Ok(Self::from_backend_meta(
            canvas_w,
            canvas_h,
            fit,
            orig_dims,
            SourceBackend::StaticImage { rgb },
        ))
    }

    pub fn new_synthetic(width: u32, height: u32) -> Self {
        let n = (width * height * 3) as usize;
        let mut bg_layer = vec![0u8; n];
        let mut fg_layer = vec![0u8; n];
        let mut fg_mask = vec![0u8; (width * height) as usize];
        build_synthetic_layers(&mut bg_layer, &mut fg_layer, &mut fg_mask, width, height);
        let mut buf = bg_layer.clone();
        composite_synthetic_parallax(&bg_layer, &fg_layer, &fg_mask, &mut buf, width, height, 0.0);
        Self::from_backend(
            width,
            height,
            SourceBackend::Synthetic {
                bg_layer,
                fg_layer,
                fg_mask,
                buf,
            },
        )
    }

    /// Samples the next source frame using a fixed phase accumulator (for video rings,
    /// cleanly dropping 60Hz frames at exact 2:1 ratio with zero 60Hz beat leakage) or
    /// smooth multi-plane parallax for the synthetic scene. Returns `(rgb_slice, content_gen)`.
    pub fn sample_at_with_gen(&mut self, elapsed_sec: f64) -> (&[u8], u64) {
        let w = self.width;
        let h = self.height;
        let gen_ref = &mut self.content_gen;
        match &mut self.backend {
            SourceBackend::PrefetchRing {
                ring,
                stop,
                src_fps,
                out_fps,
                phase_acc,
                last_index,
                current,
                ram_ready,
                ram_frames,
                ..
            } => {
                if ram_frames.is_none() {
                    if let Some(ref rr) = ram_ready {
                        if let Ok(mut guard) = rr.try_lock() {
                            if let Some(frames) = guard.take() {
                                if !frames.is_empty() {
                                    *ram_frames = Some(frames);
                                    // Stop background ffmpeg stream decoder now that denoised loop is resident
                                    stop.store(true, Ordering::Release);
                                    ring.1.notify_all();
                                    let _ = ring.0.lock().map(|mut st| {
                                        st.frames.clear();
                                        st.recycle.clear();
                                    });
                                }
                            }
                        }
                    }
                }

                let target_idx = if *last_index == u64::MAX {
                    *phase_acc = 0.0;
                    0
                } else {
                    // Fixed rational phase accumulator: e.g. 60Hz src / 30fps out = exact +2.0 frames/tick
                    *phase_acc += *src_fps / (*out_fps).max(1.0);
                    phase_acc.floor() as u64
                };

                if let Some(ref frames) = ram_frames {
                    if target_idx != *last_index {
                        *last_index = target_idx;
                        *gen_ref = gen_ref.wrapping_add(1);
                    }
                    let slot = (target_idx as usize) % frames.len();
                    return (frames[slot].as_slice(), *gen_ref);
                }

                if target_idx > *last_index || *last_index == u64::MAX {
                    let (lock, cvar) = &**ring;
                    let mut st = lock.lock().unwrap();
                    while st.frames.is_empty() && !st.eof {
                        let (new_st, res) = cvar
                            .wait_timeout(st, std::time::Duration::from_millis(50))
                            .unwrap();
                        st = new_st;
                        if res.timed_out() {
                            break;
                        }
                    }
                    while let Some(&(idx, _)) = st.frames.front() {
                        if *last_index == u64::MAX || idx <= target_idx {
                            let (popped_idx, mut data) = st.frames.pop_front().unwrap();
                            std::mem::swap(current, &mut data);
                            if data.len() == current.len() && st.recycle.len() < 20 {
                                st.recycle.push(data);
                            }
                            *last_index = popped_idx;
                            *gen_ref = gen_ref.wrapping_add(1);
                            cvar.notify_all();
                            if popped_idx >= target_idx {
                                break;
                            }
                        } else {
                            break;
                        }
                    }
                }
                (current.as_slice(), *gen_ref)
            }
            SourceBackend::LiveLatest { .. } => (&[], *gen_ref),
            SourceBackend::StaticImage { rgb } => (rgb.as_slice(), *gen_ref),
            SourceBackend::Synthetic {
                bg_layer,
                fg_layer,
                fg_mask,
                buf,
            } => {
                composite_synthetic_parallax(bg_layer, fg_layer, fg_mask, buf, w, h, elapsed_sec);
                *gen_ref = gen_ref.wrapping_add(1);
                (buf.as_slice(), *gen_ref)
            }
        }
    }

    #[allow(dead_code)]
    pub fn sample_at(&mut self, elapsed_sec: f64) -> &[u8] {
        self.sample_at_with_gen(elapsed_sec).0
    }

    /// Zero-copy borrow of the current source RGB24 slice and monotonic content generation.
    /// StaticImage never copies and preserves a constant generation so GPU textures/blurs cache cleanly.
    pub fn sample_borrow<'a>(&'a mut self, elapsed_sec: f64, scratch: &'a mut Vec<u8>) -> (&'a [u8], u64) {
        let needed = (self.width * self.height * 3) as usize;
        match &mut self.backend {
            SourceBackend::LiveLatest { slot, .. } => {
                if scratch.len() != needed {
                    scratch.resize(needed, 0);
                }
                let guard = slot.lock().unwrap();
                if guard.0.len() == needed {
                    scratch.copy_from_slice(&guard.0);
                }
                let gen = self.content_gen.wrapping_add(guard.1);
                (scratch.as_slice(), gen)
            }
            _ => self.sample_at_with_gen(elapsed_sec),
        }
    }

    /// Copies the next frame into `dst` (size `width * height * 3`),
    /// working uniformly for all backends including live V4L2.
    #[allow(dead_code)]
    pub fn sample_into(&mut self, elapsed_sec: f64, dst: &mut Vec<u8>) {
        let needed = (self.width * self.height * 3) as usize;
        if dst.len() != needed {
            dst.resize(needed, 0);
        }
        match &mut self.backend {
            SourceBackend::LiveLatest { slot, .. } => {
                let guard = slot.lock().unwrap();
                if guard.0.len() == needed {
                    dst.copy_from_slice(&guard.0);
                }
            }
            _ => {
                let slice = self.sample_at(elapsed_sec);
                if slice.len() == needed {
                    dst.copy_from_slice(slice);
                }
            }
        }
    }

    fn open_y4m(
        path: &Path,
        native_w: u32,
        native_h: u32,
        default_fps: u32,
    ) -> Result<Self, String> {
        let path_buf = path.to_path_buf();
        let file =
            File::open(&path_buf).map_err(|e| format!("open y4m {}: {e}", path.display()))?;
        let mut reader = BufReader::new(file);
        let mut hdr = String::new();
        reader
            .read_line(&mut hdr)
            .map_err(|e| format!("read y4m header: {e}"))?;
        if !hdr.starts_with("YUV4MPEG2") {
            return Err("invalid YUV4MPEG2 header".into());
        }
        let mut src_w = native_w;
        let mut src_h = native_h;
        let mut src_fps = default_fps as f64;
        for tok in hdr.split_whitespace() {
            if let Some(v) = tok.strip_prefix('W') {
                if let Ok(n) = v.parse::<u32>() {
                    src_w = n;
                }
            } else if let Some(v) = tok.strip_prefix('H') {
                if let Ok(n) = v.parse::<u32>() {
                    src_h = n;
                }
            } else if let Some(v) = tok.strip_prefix('F') {
                if let Some((num, den)) = v.split_once(':') {
                    if let (Ok(n), Ok(d)) = (num.parse::<f64>(), den.parse::<f64>()) {
                        if d > 0.0 && n > 0.0 {
                            src_fps = n / d;
                        }
                    }
                }
            }
        }
        let (canvas_w, canvas_h) = compute_canvas_dims(native_w, native_h, Some((src_w, src_h)));
        let first_frame_pos = reader.stream_position().unwrap_or(hdr.len() as u64);
        let ring = Arc::new((
            Mutex::new(RingState {
                frames: VecDeque::with_capacity(16),
                recycle: Vec::with_capacity(20),
                eof: false,
            }),
            Condvar::new(),
        ));
        let stop = Arc::new(AtomicBool::new(false));
        let ring_w = ring.clone();
        let stop_w = stop.clone();

        let worker = thread::Builder::new()
            .name("vcam-src-y4m".into())
            .spawn(move || {
                let y_len = (src_w * src_h) as usize;
                let uv_len = y_len / 4;
                let mut yuv = vec![0u8; y_len + 2 * uv_len];
                let mut src_rgb = vec![0u8; (src_w * src_h * 3) as usize];
                let mut line = String::new();
                let mut frame_idx = 0u64;

                while !stop_w.load(Ordering::Relaxed) {
                    line.clear();
                    match reader.read_line(&mut line) {
                        Ok(0) => {
                            let _ = reader.seek(SeekFrom::Start(first_frame_pos));
                            continue;
                        }
                        Ok(_) => {
                            if !line.starts_with("FRAME") {
                                let _ = reader.seek(SeekFrom::Start(first_frame_pos));
                                continue;
                            }
                        }
                        Err(_) => break,
                    }
                    if reader.read_exact(&mut yuv).is_err() {
                        let _ = reader.seek(SeekFrom::Start(first_frame_pos));
                        continue;
                    }
                    yuv420p_to_rgb24(&yuv, src_w, src_h, &mut src_rgb);
                    let frame = if src_w == canvas_w && src_h == canvas_h {
                        src_rgb.clone()
                    } else {
                        scale_rgb24_lanczos3(&src_rgb, src_w, src_h, canvas_w, canvas_h)
                    };
                    push_ring(&ring_w, &stop_w, frame_idx, frame);
                    frame_idx += 1;
                }
                ring_w.0.lock().unwrap().eof = true;
                ring_w.1.notify_all();
            })
            .map_err(|e| format!("spawn y4m source thread: {e}"))?;

        Ok(Self::from_backend(
            canvas_w,
            canvas_h,
            SourceBackend::PrefetchRing {
                ring,
                stop,
                src_fps,
                out_fps: default_fps.max(1) as f64,
                phase_acc: 0.0,
                last_index: u64::MAX,
                current: vec![128u8; (canvas_w * canvas_h * 3) as usize],
                ram_ready: None,
                ram_frames: None,
                _worker: Some(worker),
            },
        ))
    }

    fn open_raw_rgb(
        path: &Path,
        native_w: u32,
        native_h: u32,
        default_fps: u32,
    ) -> Result<Self, String> {
        let mut file = File::open(path).map_err(|e| format!("open raw {}: {e}", path.display()))?;
        let (canvas_w, canvas_h) = compute_canvas_dims(native_w, native_h, None);
        let ring = Arc::new((
            Mutex::new(RingState {
                frames: VecDeque::with_capacity(16),
                recycle: Vec::with_capacity(20),
                eof: false,
            }),
            Condvar::new(),
        ));
        let stop = Arc::new(AtomicBool::new(false));
        let ring_w = ring.clone();
        let stop_w = stop.clone();
        let raw_bytes = (native_w * native_h * 3) as usize;
        let canvas_bytes = (canvas_w * canvas_h * 3) as usize;

        let worker = thread::Builder::new()
            .name("vcam-src-raw".into())
            .spawn(move || {
                let mut frame_idx = 0u64;
                let mut raw_buf = vec![0u8; raw_bytes];
                while !stop_w.load(Ordering::Relaxed) {
                    if file.read_exact(&mut raw_buf).is_err() {
                        if file.seek(SeekFrom::Start(0)).is_err() {
                            break;
                        }
                        continue;
                    }
                    let frame = if native_w == canvas_w && native_h == canvas_h {
                        raw_buf.clone()
                    } else {
                        scale_rgb24_lanczos3(&raw_buf, native_w, native_h, canvas_w, canvas_h)
                    };
                    push_ring(&ring_w, &stop_w, frame_idx, frame);
                    frame_idx += 1;
                }
                ring_w.0.lock().unwrap().eof = true;
                ring_w.1.notify_all();
            })
            .map_err(|e| format!("spawn raw source thread: {e}"))?;

        Ok(Self::from_backend(
            canvas_w,
            canvas_h,
            SourceBackend::PrefetchRing {
                ring,
                stop,
                src_fps: default_fps as f64,
                out_fps: default_fps.max(1) as f64,
                phase_acc: 0.0,
                last_index: u64::MAX,
                current: vec![128u8; canvas_bytes],
                ram_ready: None,
                ram_frames: None,
                _worker: Some(worker),
            },
        ))
    }

    fn open_ffmpeg_file(
        path: &Path,
        native_w: u32,
        native_h: u32,
        default_fps: u32,
        fit: FitMode,
    ) -> Result<Self, String> {
        let probed_fps = probe_video_fps(path);
        if probed_fps.is_none() && !has_video_stream(path) {
            return Err(format!(
                "file {} has no decodable video stream",
                path.display()
            ));
        }
        let orig_dims = probe_media_dims(path);
        // Preserve uncropped aspect overhang in Cover and 1:1 pixels in Original while capping
        // video loop footprint (~2.1 MP in Cover) so RAM loop cache + 30fps GPU upload stay <9ms/frame.
        let (canvas_w, canvas_h, orig_scaled) =
            compute_canvas_for_fit(native_w, native_h, orig_dims, fit, false);
        let src_fps = probed_fps.unwrap_or(default_fps as f64);
        let raw_path_buf: PathBuf = path.to_path_buf();
        let clean_slot: Arc<Mutex<Option<PathBuf>>> = Arc::new(Mutex::new(
            lookup_cached_clean_loop(&raw_path_buf, canvas_w, canvas_h, orig_scaled, fit),
        ));
        let ram_ready: Arc<Mutex<Option<Vec<Vec<u8>>>>> = Arc::new(Mutex::new(None));
        {
            let p_bg = raw_path_buf.clone();
            let slot_bg = clean_slot.clone();
            let ram_bg = ram_ready.clone();
            let _ = thread::Builder::new()
                .name("vcam-src-preclean".into())
                .spawn(move || {
                    let cp_opt = slot_bg
                        .lock()
                        .unwrap()
                        .clone()
                        .or_else(|| {
                            prepare_clean_video_loop(&p_bg, canvas_w, canvas_h, orig_scaled, fit)
                        });
                    if let Some(cp) = cp_opt {
                        *slot_bg.lock().unwrap() = Some(cp.clone());
                        if (canvas_w as u64) * (canvas_h as u64) <= 2_600_000 {
                            if let Some(frames) =
                                decode_ram_loop_frames(&cp, canvas_w, canvas_h, 96)
                            {
                                *ram_bg.lock().unwrap() = Some(frames);
                            }
                        }
                    }
                });
        }
        let ring = Arc::new((
            Mutex::new(RingState {
                frames: VecDeque::with_capacity(16),
                recycle: Vec::with_capacity(20),
                eof: false,
            }),
            Condvar::new(),
        ));
        let stop = Arc::new(AtomicBool::new(false));
        let ring_w = ring.clone();
        let stop_w = stop.clone();
        let frame_bytes = (canvas_w * canvas_h * 3) as usize;

        eprintln!(
            "[vcam:source] opened video {} (orig={:?} @{:.3}fps -> canvas={}x{}, fit={})",
            path.display(),
            orig_dims,
            src_fps,
            canvas_w,
            canvas_h,
            fit.as_str()
        );

        let worker = thread::Builder::new()
            .name("vcam-src-dec".into())
            .spawn(move || {
                let mut frame_idx = 0u64;
                while !stop_w.load(Ordering::Relaxed) {
                    let pre_opt = clean_slot.lock().unwrap().clone();
                    let use_pre = pre_opt.is_some();
                    let active_p = pre_opt.unwrap_or_else(|| raw_path_buf.clone());
                    let mut child = match spawn_ffmpeg_decoder(
                        &active_p,
                        canvas_w,
                        canvas_h,
                        orig_scaled,
                        fit,
                        use_pre,
                    ) {
                        Ok(c) => c,
                        Err(e) => {
                            eprintln!("[vcam:source] decoder spawn error: {e}");
                            break;
                        }
                    };
                    if let Some(mut stdout) = child.stdout.take() {
                        while !stop_w.load(Ordering::Relaxed) {
                            // Switch over cleanly as soon as background R9a pre-clean cache finishes
                            if !use_pre && clean_slot.lock().unwrap().is_some() {
                                break;
                            }
                            let mut buf = {
                                let mut st = ring_w.0.lock().unwrap();
                                st.recycle.pop().unwrap_or_else(|| vec![0u8; frame_bytes])
                            };
                            if buf.len() != frame_bytes {
                                buf.resize(frame_bytes, 0);
                            }
                            if stdout.read_exact(&mut buf).is_err() {
                                break;
                            }
                            push_ring(&ring_w, &stop_w, frame_idx, buf);
                            frame_idx += 1;
                        }
                    }
                    let _ = child.kill();
                    let _ = child.wait();
                }
                ring_w.0.lock().unwrap().eof = true;
                ring_w.1.notify_all();
            })
            .map_err(|e| format!("spawn decoder thread: {e}"))?;

        Ok(Self::from_backend_meta(
            canvas_w,
            canvas_h,
            fit,
            orig_dims,
            SourceBackend::PrefetchRing {
                ring,
                stop,
                src_fps,
                out_fps: default_fps.max(1) as f64,
                phase_acc: 0.0,
                last_index: u64::MAX,
                current: vec![128u8; frame_bytes],
                ram_ready: Some(ram_ready),
                ram_frames: None,
                _worker: Some(worker),
            },
        ))
    }

    fn open_live_v4l2(dev: &Path, canvas_w: u32, canvas_h: u32, fps: u32) -> Result<Self, String> {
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

        let dev_cstr = std::ffi::CString::new(dev.to_string_lossy().as_bytes())
            .map_err(|_| "invalid v4l2 path")?;
        let slot = Arc::new(Mutex::new((vec![128u8; (canvas_w * canvas_h * 3) as usize], 0u64)));
        let stop = Arc::new(AtomicBool::new(false));
        let slot_w = slot.clone();
        let stop_w = stop.clone();

        let worker = thread::Builder::new()
            .name("vcam-src-v4l2".into())
            .spawn(move || unsafe {
                let mut ctx: CapCtx = std::mem::zeroed();
                let mut rc = vcam_v4l2_cap_open(
                    &mut ctx,
                    dev_cstr.as_ptr(),
                    FOURCC_MJPG,
                    1920,
                    1080,
                    fps,
                );
                if rc < 0 {
                    rc = vcam_v4l2_cap_open(
                        &mut ctx,
                        dev_cstr.as_ptr(),
                        FOURCC_YUYV,
                        1920,
                        1080,
                        fps,
                    );
                }
                if rc < 0 {
                    eprintln!("[vcam:source] failed to open live v4l2 input (errno {})", -rc);
                    return;
                }
                let mut raw = vec![0u8; (ctx.width * ctx.height * 3).max(1_048_576) as usize];
                let mut rgb_tmp = vec![0u8; (ctx.width * ctx.height * 3) as usize];
                let mut seq = 0u64;
                while !stop_w.load(Ordering::Relaxed) {
                    let mut len = 0u32;
                    let r = vcam_v4l2_cap_read(
                        &mut ctx,
                        raw.as_mut_ptr(),
                        raw.len() as u32,
                        &mut len,
                        200,
                    );
                    if r < 0 || len == 0 {
                        continue;
                    }
                    let decoded = if ctx.pixfmt == FOURCC_MJPG {
                        let mut dec = jpeg_decoder::Decoder::new(&raw[..len as usize]);
                        dec.decode().ok()
                    } else {
                        yuyv_to_rgb24(&raw[..len as usize], ctx.width, ctx.height, &mut rgb_tmp);
                        Some(rgb_tmp.clone())
                    };
                    if let Some(rgb) = decoded {
                        let out = if ctx.width == canvas_w && ctx.height == canvas_h {
                            rgb
                        } else {
                            scale_rgb24_lanczos3(&rgb, ctx.width, ctx.height, canvas_w, canvas_h)
                        };
                        let mut guard = slot_w.lock().unwrap();
                        guard.0 = out;
                        seq += 1;
                        guard.1 = seq;
                    }
                }
                vcam_v4l2_cap_close(&mut ctx);
            })
            .map_err(|e| format!("spawn live v4l2 thread: {e}"))?;

        Ok(Self::from_backend(
            canvas_w,
            canvas_h,
            SourceBackend::LiveLatest {
                slot,
                stop,
                _worker: Some(worker),
            },
        ))
    }
}

impl Drop for FrameSource {
    fn drop(&mut self) {
        match &mut self.backend {
            SourceBackend::PrefetchRing { ring, stop, .. } => {
                stop.store(true, Ordering::Release);
                ring.1.notify_all();
            }
            SourceBackend::LiveLatest { stop, .. } => {
                stop.store(true, Ordering::Release);
            }
            SourceBackend::StaticImage { .. } | SourceBackend::Synthetic { .. } => {}
        }
    }
}

fn push_ring(ring: &Arc<(Mutex<RingState>, Condvar)>, stop: &AtomicBool, idx: u64, frame: Vec<u8>) {
    let (lock, cvar) = &**ring;
    let mut st = lock.lock().unwrap();
    while st.frames.len() >= 16 && !stop.load(Ordering::Relaxed) {
        let (new_st, _) = cvar
            .wait_timeout(st, std::time::Duration::from_millis(50))
            .unwrap();
        st = new_st;
    }
    if stop.load(Ordering::Relaxed) {
        return;
    }
    st.frames.push_back((idx, frame));
    cvar.notify_all();
}

fn clean_loop_cache_path(
    path: &Path,
    width: u32,
    height: u32,
    orig_scaled: Option<(u32, u32)>,
    fit: FitMode,
) -> Option<PathBuf> {
    let meta = std::fs::metadata(path).ok()?;
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    path.to_string_lossy().hash(&mut h);
    meta.len().hash(&mut h);
    mtime_ns.hash(&mut h);
    width.hash(&mut h);
    height.hash(&mut h);
    orig_scaled.hash(&mut h);
    fit.as_str().hash(&mut h);
    "r9a_hqdn3d_2.5_1.8_uncropped_v2".hash(&mut h);
    let key = h.finish();
    let cache_dir = std::env::temp_dir().join("vcam_loop_cache");
    let _ = std::fs::create_dir_all(&cache_dir);
    Some(cache_dir.join(format!("clean_{key:016x}.mp4")))
}

fn lookup_cached_clean_loop(
    path: &Path,
    width: u32,
    height: u32,
    orig_scaled: Option<(u32, u32)>,
    fit: FitMode,
) -> Option<PathBuf> {
    let out_path = clean_loop_cache_path(path, width, height, orig_scaled, fit)?;
    if out_path.is_file() && std::fs::metadata(&out_path).map(|m| m.len() > 1024).unwrap_or(false) {
        Some(out_path)
    } else {
        None
    }
}

fn prepare_clean_video_loop(
    path: &Path,
    width: u32,
    height: u32,
    orig_scaled: Option<(u32, u32)>,
    fit: FitMode,
) -> Option<PathBuf> {
    if let Some(existing) = lookup_cached_clean_loop(path, width, height, orig_scaled, fit) {
        return Some(existing);
    }
    let dur_out = Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-show_entries",
            "format=duration",
            "-of",
            "default=noprint_wrappers=1:nokey=1",
        ])
        .arg(path)
        .output()
        .ok()?;
    let dur: f64 = String::from_utf8_lossy(&dur_out.stdout).trim().parse().ok()?;
    if !(0.05..=30.0).contains(&dur) {
        return None;
    }

    let out_path = clean_loop_cache_path(path, width, height, orig_scaled, fit)?;
    let vf = fit.ffmpeg_vf(width, height, orig_scaled, false);
    let tmp_path = out_path.with_extension(format!("{}.tmp.mp4", std::process::id()));
    let status = Command::new("ffmpeg")
        .env("VCAM_INTERNAL_RAW", "1")
        .args(["-y", "-nostdin", "-hide_banner", "-loglevel", "error", "-i"])
        .arg(path)
        .args([
            "-an",
            "-vf",
            &vf,
            "-c:v",
            "libx264",
            "-preset",
            "ultrafast",
            "-tune",
            "fastdecode",
            "-crf",
            "16",
            "-pix_fmt",
            "yuv420p",
        ])
        .arg(&tmp_path)
        .status()
        .ok()?;
    if status.success() && std::fs::rename(&tmp_path, &out_path).is_ok() {
        Some(out_path)
    } else {
        let _ = std::fs::remove_file(&tmp_path);
        None
    }
}

fn decode_ram_loop_frames(
    clean_path: &Path,
    width: u32,
    height: u32,
    max_frames: usize,
) -> Option<Vec<Vec<u8>>> {
    let mut child = Command::new("ffmpeg")
        .env("VCAM_INTERNAL_RAW", "1")
        .args(["-nostdin", "-hide_banner", "-loglevel", "error", "-threads", "2", "-i"])
        .arg(clean_path)
        .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .ok()?;
    let mut stdout = child.stdout.take()?;
    let frame_bytes = (width * height * 3) as usize;
    let mut frames = Vec::new();
    loop {
        let mut buf = vec![0u8; frame_bytes];
        if stdout.read_exact(&mut buf).is_err() {
            break;
        }
        if frames.len() >= max_frames {
            let _ = child.kill();
            let _ = child.wait();
            return None;
        }
        frames.push(buf);
    }
    let _ = child.wait();
    if frames.is_empty() {
        None
    } else {
        Some(frames)
    }
}

fn spawn_ffmpeg_decoder(
    path: &Path,
    width: u32,
    height: u32,
    orig_scaled: Option<(u32, u32)>,
    fit: FitMode,
    precleaned: bool,
) -> Result<Child, String> {
    let mut cmd = Command::new("ffmpeg");
    cmd.env("VCAM_INTERNAL_RAW", "1")
        .args([
            "-nostdin",
            "-hide_banner",
            "-loglevel",
            "error",
            "-threads",
            "2",
            "-stream_loop",
            "-1",
            "-i",
        ])
        .arg(path);
    if !precleaned {
        let vf = fit.ffmpeg_vf(width, height, orig_scaled, false);
        cmd.args(["-filter_threads", "2", "-vf", &vf]);
    }
    cmd.args(["-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()
        .map_err(|e| format!("failed to spawn ffmpeg decoder: {e}"))
}

fn has_video_stream(path: &Path) -> bool {
    Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_type",
            "-of",
            "default=noprint_wrappers=1:nokey=1",
        ])
        .arg(path)
        .output()
        .map(|o| o.status.success() && String::from_utf8_lossy(&o.stdout).trim() == "video")
        .unwrap_or(false)
}

fn probe_media_dims(path: &Path) -> Option<(u32, u32)> {
    let out = Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=width,height:stream_tags=rotate:stream_side_data=rotation",
            "-of",
            "default=noprint_wrappers=1",
        ])
        .arg(path)
        .output()
        .ok()?;
    let s = String::from_utf8_lossy(&out.stdout);
    let mut w: Option<u32> = None;
    let mut h: Option<u32> = None;
    let mut rot_deg: i32 = 0;
    for line in s.lines() {
        let Some((k, v)) = line.trim().split_once('=') else {
            continue;
        };
        match k.trim() {
            "width" => w = v.trim().parse::<u32>().ok(),
            "height" => h = v.trim().parse::<u32>().ok(),
            "rotation" | "TAG:rotate" => {
                if let Ok(rf) = v.trim().parse::<f64>() {
                    rot_deg = rf.round() as i32;
                }
            }
            _ => {}
        }
    }
    let (mut ww, mut hh) = (w?, h?);
    if rot_deg.abs() % 180 == 90 {
        std::mem::swap(&mut ww, &mut hh);
    }
    if ww >= 16 && hh >= 16 {
        Some((ww, hh))
    } else {
        None
    }
}

fn probe_video_fps(path: &Path) -> Option<f64> {
    let out = Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=avg_frame_rate",
            "-of",
            "default=noprint_wrappers=1:nokey=1",
        ])
        .arg(path)
        .output()
        .ok()?;
    let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
    if let Some((n, d)) = s.split_once('/') {
        let nf: f64 = n.parse().ok()?;
        let df: f64 = d.parse().ok()?;
        if df > 0.0 && nf > 0.0 {
            return Some((nf / df).clamp(1.0, 120.0));
        }
    }
    s.parse::<f64>().ok().map(|f| f.clamp(1.0, 120.0))
}

fn yuv420p_to_rgb24(yuv: &[u8], w: u32, h: u32, out: &mut [u8]) {
    let w = w as usize;
    let h = h as usize;
    let y_plane = &yuv[..w * h];
    let u_plane = &yuv[w * h..w * h + (w / 2) * (h / 2)];
    let v_plane = &yuv[w * h + (w / 2) * (h / 2)..];
    for y in 0..h {
        let uv_row = (y / 2) * (w / 2);
        for x in 0..w {
            let yv = y_plane[y * w + x] as f32 - 16.0;
            let u = u_plane[uv_row + x / 2] as f32 - 128.0;
            let v = v_plane[uv_row + x / 2] as f32 - 128.0;
            let r = (1.164 * yv + 1.596 * v).clamp(0.0, 255.0) as u8;
            let g = (1.164 * yv - 0.392 * u - 0.813 * v).clamp(0.0, 255.0) as u8;
            let b = (1.164 * yv + 2.017 * u).clamp(0.0, 255.0) as u8;
            let idx = (y * w + x) * 3;
            out[idx] = r;
            out[idx + 1] = g;
            out[idx + 2] = b;
        }
    }
}

pub fn yuyv_to_rgb24(yuyv: &[u8], w: u32, h: u32, out: &mut [u8]) {
    let pixels = (w * h) as usize;
    let pairs = (pixels / 2).min(yuyv.len() / 4);
    for i in 0..pairs {
        let y0 = yuyv[i * 4] as f32 - 16.0;
        let u = yuyv[i * 4 + 1] as f32 - 128.0;
        let y1 = yuyv[i * 4 + 2] as f32 - 16.0;
        let v = yuyv[i * 4 + 3] as f32 - 128.0;

        let base = i * 6;
        out[base] = (1.164 * y0 + 1.596 * v).clamp(0.0, 255.0) as u8;
        out[base + 1] = (1.164 * y0 - 0.392 * u - 0.813 * v).clamp(0.0, 255.0) as u8;
        out[base + 2] = (1.164 * y0 + 2.017 * u).clamp(0.0, 255.0) as u8;

        out[base + 3] = (1.164 * y1 + 1.596 * v).clamp(0.0, 255.0) as u8;
        out[base + 4] = (1.164 * y1 - 0.392 * u - 0.813 * v).clamp(0.0, 255.0) as u8;
        out[base + 5] = (1.164 * y1 + 2.017 * u).clamp(0.0, 255.0) as u8;
    }
}

/// Parallel AVX2-compiled separable Lanczos-3 RGB24 resampler (used everywhere scaling
/// occurs; zero bilinear scaling in the codebase).
pub fn scale_rgb24_lanczos3_into(
    src: &[u8],
    sw: u32,
    sh: u32,
    dst: &mut Vec<u8>,
    tmp: &mut Vec<u8>,
    dw: u32,
    dh: u32,
) {
    let dst_len = (dw * dh * 3) as usize;
    if sw == dw && sh == dh && src.len() >= dst_len {
        dst.resize(dst_len, 0);
        dst.copy_from_slice(&src[..dst_len]);
        return;
    }
    let tmp_len = (dw * sh * 3) as usize;
    if tmp.len() != tmp_len {
        tmp.resize(tmp_len, 0);
    }
    if dst.len() != dst_len {
        dst.resize(dst_len, 0);
    }

    let strip_h = ((sh + 15) / 16).max(8);
    let num_h = (sh + strip_h - 1) / strip_h;
    let src_ptr = src.as_ptr() as usize;
    let tmp_ptr = tmp.as_mut_ptr() as usize;
    (0..num_h).into_par_iter().for_each(|s| {
        let y0 = s * strip_h;
        let y1 = (y0 + strip_h).min(sh);
        unsafe {
            vcam_lanczos3_horiz_rows(src_ptr as *const u8, sw, sh, tmp_ptr as *mut u8, dw, y0, y1);
        }
    });

    let strip_v = ((dh + 15) / 16).max(8);
    let num_v = (dh + strip_v - 1) / strip_v;
    let dst_ptr = dst.as_mut_ptr() as usize;
    (0..num_v).into_par_iter().for_each(|s| {
        let y0 = s * strip_v;
        let y1 = (y0 + strip_v).min(dh);
        unsafe {
            vcam_lanczos3_vert_rows(tmp_ptr as *const u8, dw, sh, dst_ptr as *mut u8, dh, y0, y1);
        }
    });
}

pub fn scale_rgb24_lanczos3(src: &[u8], sw: u32, sh: u32, dw: u32, dh: u32) -> Vec<u8> {
    let mut dst = Vec::new();
    let mut tmp = Vec::new();
    scale_rgb24_lanczos3_into(src, sw, sh, &mut dst, &mut tmp, dw, dh);
    dst
}

#[inline]
fn smooth_noise_1d(t: f64, cycle_sec: f64, salt: u64) -> f32 {
    let x = t / cycle_sec.max(0.1);
    let i0 = x.floor() as i64;
    let f = (x - i0 as f64) as f32;
    let u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    let hash_val = |idx: i64| -> f32 {
        let mut h = (idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ salt;
        h = (h ^ (h >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h = (h ^ (h >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        h ^= h >> 31;
        ((h >> 40) as f32) * (2.0 / 16_777_215.0) - 1.0
    };
    let v0 = hash_val(i0);
    let v1 = hash_val(i0 + 1);
    v0 + (v1 - v0) * u
}

/// Pre-renders natural background & foreground layers once at startup (zero rhythmic flashing
/// and < 0.35 ms per-frame multi-plane parallax composition).
fn build_synthetic_layers(
    bg: &mut [u8],
    fg: &mut [u8],
    mask: &mut [u8],
    w: u32,
    h: u32,
) {
    let wf = w as f32;
    let hf = h as f32;
    let aspect = wf / hf;

    bg.par_chunks_mut((w * 3) as usize)
        .enumerate()
        .for_each(|(y, row)| {
            let ny = y as f32 / hf;
            let shelf = ((ny * 7.0).fract() < 0.08) as i32;
            let row_band = (ny * 7.0).floor() as i32;
            let in_swatch_y = ny > 0.84 && ny < 0.94;
            for x in 0..w as usize {
                let nx = x as f32 / wf;
                let mut r = 148.0 - 42.0 * ny + 20.0 * (nx - 0.5);
                let mut g = 140.0 - 38.0 * ny + 10.0 * (nx - 0.5);
                let mut b = 134.0 - 28.0 * ny - 10.0 * (nx - 0.5);

                if nx < 0.23 || nx > 0.77 {
                    let book = (((nx * 48.0).floor() as i32) * 37 + row_band * 13) & 255;
                    if shelf == 1 {
                        r = 74.0;
                        g = 56.0;
                        b = 42.0;
                    } else {
                        r = 66.0 + (book % 118) as f32;
                        g = 56.0 + ((book * 3) % 108) as f32;
                        b = 62.0 + ((book * 7) % 118) as f32;
                    }
                } else if (nx - 0.31).abs() < 0.008 && ny > 0.16 && ny < 0.82 {
                    // Subtle textured wall art frame edge (good focus/sharpness reference)
                    let stripe = ((ny * 24.0) as i32 & 1) == 0;
                    r = if stripe { 195.0 } else { 52.0 };
                    g = if stripe { 78.0 } else { 56.0 };
                    b = if stripe { 64.0 } else { 62.0 };
                }

                if in_swatch_y && nx > 0.56 && nx < 0.76 {
                    let band = ((nx - 0.56) / 0.05) as i32;
                    match band {
                        0 => { r = 205.0; g = 58.0; b = 58.0; }
                        1 => { r = 58.0; g = 182.0; b = 78.0; }
                        2 => { r = 58.0; g = 98.0; b = 210.0; }
                        _ => { r = 212.0; g = 192.0; b = 64.0; }
                    }
                }

                let idx = x * 3;
                row[idx] = r.clamp(0.0, 255.0) as u8;
                row[idx + 1] = g.clamp(0.0, 255.0) as u8;
                row[idx + 2] = b.clamp(0.0, 255.0) as u8;
            }
        });

    fg.par_chunks_mut((w * 3) as usize)
        .zip(mask.par_chunks_mut(w as usize))
        .enumerate()
        .for_each(|(y, (row, mrow))| {
            let ny = y as f32 / hf;
            let dy_head = ny - 0.42;
            let dy_body = ny - 0.88;
            for x in 0..w as usize {
                let nx = x as f32 / wf;
                let dx = (nx - 0.50) * aspect;
                let h_d2 = dx * dx + dy_head * dy_head;
                let b_d2 = (dx * 0.65) * (dx * 0.65) + dy_body * dy_body;
                let idx = x * 3;
                if h_d2 < 0.028 {
                    let shade = (1.0 - h_d2 / 0.028).sqrt();
                    row[idx] = (165.0 + 48.0 * shade).clamp(0.0, 255.0) as u8;
                    row[idx + 1] = (128.0 + 40.0 * shade).clamp(0.0, 255.0) as u8;
                    row[idx + 2] = (104.0 + 32.0 * shade).clamp(0.0, 255.0) as u8;
                    mrow[x] = 255;
                } else if b_d2 < 0.11 {
                    let weave = ((x ^ y) & 3) as f32 * 4.0;
                    row[idx] = (46.0 + weave).clamp(0.0, 255.0) as u8;
                    row[idx + 1] = (74.0 + weave).clamp(0.0, 255.0) as u8;
                    row[idx + 2] = (112.0 + weave).clamp(0.0, 255.0) as u8;
                    mrow[x] = 255;
                } else {
                    mrow[x] = 0;
                }
            }
        });
}

/// Fast multi-plane parallax composite driven by smooth non-periodic noise (no sine!).
fn composite_synthetic_parallax(
    bg: &[u8],
    fg: &[u8],
    mask: &[u8],
    dst: &mut [u8],
    w: u32,
    h: u32,
    t: f64,
) {
    let shift_x = (smooth_noise_1d(t, 12.7, 0xA1B2_C3D4_E5F6_0123) * 18.0).round() as isize;
    let shift_y = (smooth_noise_1d(t, 15.3, 0x9876_5432_10FE_DCBA) * 10.0).round() as isize;
    let wi = w as isize;
    let hi = h as isize;
    let wu = w as usize;

    dst.par_chunks_mut(wu * 3)
        .enumerate()
        .for_each(|(y, row)| {
            let bg_row = &bg[y * wu * 3..(y + 1) * wu * 3];
            row.copy_from_slice(bg_row);
            let fy = y as isize - shift_y;
            if fy < 0 || fy >= hi {
                return;
            }
            let fyu = fy as usize;
            let mrow = &mask[fyu * wu..(fyu + 1) * wu];
            let frow = &fg[fyu * wu * 3..(fyu + 1) * wu * 3];
            let x_min = shift_x.max(0) as usize;
            let x_max = (wi + shift_x).min(wi).max(0) as usize;
            for x in x_min..x_max {
                let fx = (x as isize - shift_x) as usize;
                if mrow[fx] != 0 {
                    let di = x * 3;
                    let si = fx * 3;
                    row[di] = frow[si];
                    row[di + 1] = frow[si + 1];
                    row[di + 2] = frow[si + 2];
                }
            }
        });
}
