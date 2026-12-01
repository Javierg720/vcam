//! Stage 1: Source — decodes a file or live V4L2 input at the profile's native mode,
//! loops seamlessly without re-encoding the source, and indexes frames by monotonic time
//! so output emission is never tied to file cadence.

use crate::profile::{FOURCC_MJPG, FOURCC_YUYV};
use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufRead, BufReader, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FitMode {
    Cover,
    Contain,
}

impl FitMode {
    pub fn from_str(s: &str) -> Self {
        if s.eq_ignore_ascii_case("contain") {
            Self::Contain
        } else {
            Self::Cover
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Cover => "cover",
            Self::Contain => "contain",
        }
    }

    fn ffmpeg_vf(&self, w: u32, h: u32) -> String {
        match self {
            Self::Cover => format!(
                "scale={w}:{h}:force_original_aspect_ratio=increase:flags=bicubic,crop={w}:{h}"
            ),
            Self::Contain => format!(
                "scale={w}:{h}:force_original_aspect_ratio=decrease:flags=bicubic,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2:black"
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
        base_elapsed: Option<f64>,
        last_index: u64,
        current: Vec<u8>,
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
        buf: Vec<u8>,
    },
}

struct RingState {
    frames: VecDeque<(u64, Vec<u8>)>,
    eof: bool,
}

pub struct FrameSource {
    pub width: u32,
    pub height: u32,
    backend: SourceBackend,
}

impl FrameSource {
    pub fn open(spec: Option<&str>, native_w: u32, native_h: u32, default_fps: u32) -> Result<Self, String> {
        Self::open_with_fit(spec, native_w, native_h, default_fps, FitMode::Cover)
    }

    pub fn open_with_fit(
        spec: Option<&str>,
        native_w: u32,
        native_h: u32,
        default_fps: u32,
        fit: FitMode,
    ) -> Result<Self, String> {
        let Some(spec_str) = spec else {
            return Ok(Self::new_synthetic(native_w, native_h));
        };
        if spec_str.is_empty() || spec_str.starts_with("synthetic://") {
            return Ok(Self::new_synthetic(native_w, native_h));
        }
        if let Some(dev) = spec_str.strip_prefix("v4l2://") {
            return Self::open_live_v4l2(Path::new(dev), native_w, native_h, default_fps);
        }
        let path = Path::new(spec_str);
        if spec_str.starts_with("/dev/video") {
            return Self::open_live_v4l2(path, native_w, native_h, default_fps);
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

    fn open_static_image(path: &Path, native_w: u32, native_h: u32, fit: FitMode) -> Result<Self, String> {
        let vf = fit.ffmpeg_vf(native_w, native_h);
        let output = Command::new("ffmpeg")
            .env("VCAM_INTERNAL_RAW", "1")
            .args([
                "-nostdin",
                "-hide_banner",
                "-loglevel",
                "error",
                "-i",
            ])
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

        let expected = (native_w * native_h * 3) as usize;
        if !output.status.success() || output.stdout.len() < expected {
            let err_msg = String::from_utf8_lossy(&output.stderr).trim().to_string();
            return Err(format!(
                "failed to decode image {}: {}",
                path.display(),
                if err_msg.is_empty() { "invalid or unsupported image" } else { &err_msg }
            ));
        }
        let mut rgb = output.stdout;
        rgb.truncate(expected);
        eprintln!(
            "[vcam:source] decoded static image {} ({}x{}, fit={})",
            path.display(),
            native_w,
            native_h,
            fit.as_str()
        );
        Ok(Self {
            width: native_w,
            height: native_h,
            backend: SourceBackend::StaticImage { rgb },
        })
    }

    pub fn new_synthetic(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            backend: SourceBackend::Synthetic {
                buf: vec![128u8; (width * height * 3) as usize],
            },
        }
    }

    /// Samples the source at monotonic wall-clock `elapsed_sec`.
    /// Completely decoupled from output frame rate and loops seamlessly.
    pub fn sample_at(&mut self, elapsed_sec: f64) -> &[u8] {
        let w = self.width;
        let h = self.height;
        match &mut self.backend {
            SourceBackend::PrefetchRing {
                ring,
                src_fps,
                base_elapsed,
                last_index,
                current,
                ..
            } => {
                let base = *base_elapsed.get_or_insert(elapsed_sec);
                let local_elapsed = (elapsed_sec - base).max(0.0);
                let target_idx = (local_elapsed * *src_fps).floor() as u64;
                if target_idx > *last_index || *last_index == u64::MAX {
                    let (lock, cvar) = &**ring;
                    let mut st = lock.lock().unwrap();
                    // Wait briefly for at least one frame on startup
                    while st.frames.is_empty() && !st.eof {
                        let (new_st, res) = cvar
                            .wait_timeout(st, std::time::Duration::from_millis(50))
                            .unwrap();
                        st = new_st;
                        if res.timed_out() {
                            break;
                        }
                    }
                    // Advance monotonically up to target_idx without skipping past available buffer
                    while let Some(&(idx, _)) = st.frames.front() {
                        if *last_index == u64::MAX || idx <= target_idx {
                            let (popped_idx, data) = st.frames.pop_front().unwrap();
                            *current = data;
                            *last_index = popped_idx;
                            cvar.notify_all();
                            if popped_idx >= target_idx {
                                break;
                            }
                        } else {
                            break;
                        }
                    }
                }
                current.as_slice()
            }
            SourceBackend::LiveLatest { slot, .. } => {
                let _ = slot;
                &[]
            }
            SourceBackend::StaticImage { rgb } => rgb.as_slice(),
            SourceBackend::Synthetic { buf } => {
                render_synthetic_scene(buf, w, h, elapsed_sec);
                buf.as_slice()
            }
        }
    }

    /// Copies the frame at `elapsed_sec` into `dst` (size `width * height * 3`),
    /// working uniformly for all backends including live V4L2.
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

    fn open_y4m(path: &Path, native_w: u32, native_h: u32, default_fps: u32) -> Result<Self, String> {
        let path_buf = path.to_path_buf();
        let file = File::open(&path_buf).map_err(|e| format!("open y4m {}: {e}", path.display()))?;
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
        let first_frame_pos = reader.stream_position().unwrap_or(hdr.len() as u64);
        let ring = Arc::new((
            Mutex::new(RingState {
                frames: VecDeque::with_capacity(16),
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
                    let frame = if src_w == native_w && src_h == native_h {
                        src_rgb.clone()
                    } else {
                        scale_rgb24_bilinear(&src_rgb, src_w, src_h, native_w, native_h)
                    };
                    push_ring(&ring_w, &stop_w, frame_idx, frame);
                    frame_idx += 1;
                }
                ring_w.0.lock().unwrap().eof = true;
                ring_w.1.notify_all();
            })
            .map_err(|e| format!("spawn y4m source thread: {e}"))?;

        Ok(Self {
            width: native_w,
            height: native_h,
            backend: SourceBackend::PrefetchRing {
                ring,
                stop,
                src_fps,
                base_elapsed: None,
                last_index: u64::MAX,
                current: vec![128u8; (native_w * native_h * 3) as usize],
                _worker: Some(worker),
            },
        })
    }

    fn open_raw_rgb(path: &Path, native_w: u32, native_h: u32, default_fps: u32) -> Result<Self, String> {
        let mut file = File::open(path).map_err(|e| format!("open raw {}: {e}", path.display()))?;
        let ring = Arc::new((
            Mutex::new(RingState {
                frames: VecDeque::with_capacity(16),
                eof: false,
            }),
            Condvar::new(),
        ));
        let stop = Arc::new(AtomicBool::new(false));
        let ring_w = ring.clone();
        let stop_w = stop.clone();
        let frame_bytes = (native_w * native_h * 3) as usize;

        let worker = thread::Builder::new()
            .name("vcam-src-raw".into())
            .spawn(move || {
                let mut frame_idx = 0u64;
                while !stop_w.load(Ordering::Relaxed) {
                    let mut buf = vec![0u8; frame_bytes];
                    if file.read_exact(&mut buf).is_err() {
                        if file.seek(SeekFrom::Start(0)).is_err() {
                            break;
                        }
                        continue;
                    }
                    push_ring(&ring_w, &stop_w, frame_idx, buf);
                    frame_idx += 1;
                }
                ring_w.0.lock().unwrap().eof = true;
                ring_w.1.notify_all();
            })
            .map_err(|e| format!("spawn raw source thread: {e}"))?;

        Ok(Self {
            width: native_w,
            height: native_h,
            backend: SourceBackend::PrefetchRing {
                ring,
                stop,
                src_fps: default_fps as f64,
                base_elapsed: None,
                last_index: u64::MAX,
                current: vec![128u8; frame_bytes],
                _worker: Some(worker),
            },
        })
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
            return Err(format!("file {} has no decodable video stream", path.display()));
        }
        let src_fps = probed_fps.unwrap_or(default_fps as f64);
        let path_buf: PathBuf = path.to_path_buf();
        let ring = Arc::new((
            Mutex::new(RingState {
                frames: VecDeque::with_capacity(16),
                eof: false,
            }),
            Condvar::new(),
        ));
        let stop = Arc::new(AtomicBool::new(false));
        let ring_w = ring.clone();
        let stop_w = stop.clone();
        let frame_bytes = (native_w * native_h * 3) as usize;

        let worker = thread::Builder::new()
            .name("vcam-src-dec".into())
            .spawn(move || {
                let mut frame_idx = 0u64;
                while !stop_w.load(Ordering::Relaxed) {
                    let mut child = match spawn_ffmpeg_decoder(&path_buf, native_w, native_h, fit) {
                        Ok(c) => c,
                        Err(e) => {
                            eprintln!("[vcam:source] decoder spawn error: {e}");
                            break;
                        }
                    };
                    if let Some(mut stdout) = child.stdout.take() {
                        while !stop_w.load(Ordering::Relaxed) {
                            let mut buf = vec![0u8; frame_bytes];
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

        Ok(Self {
            width: native_w,
            height: native_h,
            backend: SourceBackend::PrefetchRing {
                ring,
                stop,
                src_fps,
                base_elapsed: None,
                last_index: u64::MAX,
                current: vec![128u8; frame_bytes],
                _worker: Some(worker),
            },
        })
    }

    fn open_live_v4l2(dev: &Path, native_w: u32, native_h: u32, fps: u32) -> Result<Self, String> {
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
        let slot = Arc::new(Mutex::new((vec![128u8; (native_w * native_h * 3) as usize], 0u64)));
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
                    native_w,
                    native_h,
                    fps,
                );
                if rc < 0 {
                    rc = vcam_v4l2_cap_open(
                        &mut ctx,
                        dev_cstr.as_ptr(),
                        FOURCC_YUYV,
                        native_w,
                        native_h,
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
                    let r = vcam_v4l2_cap_read(&mut ctx, raw.as_mut_ptr(), raw.len() as u32, &mut len, 200);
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
                        let out = if ctx.width == native_w && ctx.height == native_h {
                            rgb
                        } else {
                            scale_rgb24_bilinear(&rgb, ctx.width, ctx.height, native_w, native_h)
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

        Ok(Self {
            width: native_w,
            height: native_h,
            backend: SourceBackend::LiveLatest {
                slot,
                stop,
                _worker: Some(worker),
            },
        })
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

fn spawn_ffmpeg_decoder(path: &Path, width: u32, height: u32, fit: FitMode) -> Result<Child, String> {
    let vf = fit.ffmpeg_vf(width, height);
    Command::new("ffmpeg")
        .env("VCAM_INTERNAL_RAW", "1")
        .args([
            "-nostdin",
            "-hide_banner",
            "-loglevel",
            "error",
            "-stream_loop",
            "-1",
            "-i",
        ])
        .arg(path)
        .args([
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

fn scale_rgb24_bilinear(src: &[u8], sw: u32, sh: u32, dw: u32, dh: u32) -> Vec<u8> {
    let mut dst = vec![0u8; (dw * dh * 3) as usize];
    let sw_f = sw as f32;
    let sh_f = sh as f32;
    let dw_f = dw as f32;
    let dh_f = dh as f32;
    for y in 0..dh {
        let sy = ((y as f32 + 0.5) * sh_f / dh_f - 0.5).clamp(0.0, (sh - 1) as f32);
        let y0 = sy.floor() as u32;
        let y1 = (y0 + 1).min(sh - 1);
        let fy = sy - y0 as f32;
        for x in 0..dw {
            let sx = ((x as f32 + 0.5) * sw_f / dw_f - 0.5).clamp(0.0, (sw - 1) as f32);
            let x0 = sx.floor() as u32;
            let x1 = (x0 + 1).min(sw - 1);
            let fx = sx - x0 as f32;
            let i00 = ((y0 * sw + x0) * 3) as usize;
            let i10 = ((y0 * sw + x1) * 3) as usize;
            let i01 = ((y1 * sw + x0) * 3) as usize;
            let i11 = ((y1 * sw + x1) * 3) as usize;
            let di = ((y * dw + x) * 3) as usize;
            for c in 0..3 {
                let top = src[i00 + c] as f32 * (1.0 - fx) + src[i10 + c] as f32 * fx;
                let bot = src[i01 + c] as f32 * (1.0 - fx) + src[i11 + c] as f32 * fx;
                dst[di + c] = (top * (1.0 - fy) + bot * fy).round().clamp(0.0, 255.0) as u8;
            }
        }
    }
    dst
}

/// Naturalistic richly textured office scene with sharp vertical edges (for rolling shutter
/// & sharpness/focus verification), color patches (for saturation & WB verification), and
/// smooth motion + periodic lighting transitions (to exercise AE/AF/AWB hunting).
fn render_synthetic_scene(buf: &mut [u8], w: u32, h: u32, t: f64) {
    use rayon::prelude::*;
    let wf = w as f32;
    let hf = h as f32;
    let tf = t as f32;

    // Gentle scene lighting phase every 12s (keeps normal mid-brightness most of the time)
    let phase = (t % 12.0) as f32;
    let light_mult = if phase > 8.0 && phase < 10.0 { 0.72 } else { 1.0 };
    let warm_shift = if phase > 8.0 && phase < 10.0 { 1.08 } else { 1.0 };

    // Smoothly swaying foreground vertical bar + subject silhouette
    let sway_x = 0.5 + 0.14 * (tf * 1.1).sin();
    let bar_x = 0.25 + 0.12 * (tf * 1.9).sin();
    let aspect = wf / hf;

    buf.par_chunks_mut((w * 3) as usize)
        .enumerate()
        .for_each(|(y, row)| {
            let ny = y as f32 / hf;
            let dy_head = ny - 0.42;
            let dy_body = ny - 0.88;
            let in_bar_y = ny > 0.15 && ny < 0.85;
            let stripe = ((ny * 20.0) as i32 & 1) == 0;
            let in_swatch_y = ny > 0.84 && ny < 0.94;
            let shelf = ((ny * 7.0).fract() < 0.08) as i32;
            let row_band = (ny * 7.0).floor() as i32;

            for x in 0..w as usize {
                let nx = x as f32 / wf;
                let mut r = (145.0 - 45.0 * ny + 22.0 * (nx - 0.5)) * warm_shift;
                let mut g = 138.0 - 40.0 * ny + 10.0 * (nx - 0.5);
                let mut b = (132.0 - 30.0 * ny - 12.0 * (nx - 0.5)) / warm_shift;

                if nx < 0.22 || nx > 0.78 {
                    let book = (((nx * 48.0).floor() as i32) * 37 + row_band * 13) & 255;
                    if shelf == 1 {
                        r = 72.0; g = 54.0; b = 40.0;
                    } else {
                        r = 65.0 + (book % 120) as f32;
                        g = 55.0 + ((book * 3) % 110) as f32;
                        b = 60.0 + ((book * 7) % 120) as f32;
                    }
                }

                if in_bar_y && (nx - bar_x).abs() < 0.015 {
                    r = if stripe { 225.0 } else { 35.0 };
                    g = if stripe { 65.0 } else { 40.0 };
                    b = if stripe { 55.0 } else { 45.0 };
                }

                let dx = (nx - sway_x) * aspect;
                let h_d2 = dx * dx + dy_head * dy_head;
                if h_d2 < 0.028 {
                    let shade = (1.0 - h_d2 / 0.028).sqrt();
                    r = 165.0 + 50.0 * shade;
                    g = 128.0 + 42.0 * shade;
                    b = 104.0 + 34.0 * shade;
                } else if (dx * 0.65) * (dx * 0.65) + dy_body * dy_body < 0.11 {
                    let weave = ((x ^ y) & 3) as f32 * 4.0;
                    r = 46.0 + weave;
                    g = 74.0 + weave;
                    b = 112.0 + weave;
                }

                if in_swatch_y && nx > 0.56 && nx < 0.76 {
                    let band = ((nx - 0.56) / 0.05) as i32;
                    match band {
                        0 => { r = 210.0; g = 55.0; b = 55.0; }
                        1 => { r = 55.0; g = 185.0; b = 75.0; }
                        2 => { r = 55.0; g = 95.0; b = 215.0; }
                        _ => { r = 215.0; g = 195.0; b = 60.0; }
                    }
                }

                let idx = x * 3;
                row[idx] = (r * light_mult).clamp(0.0, 255.0) as u8;
                row[idx + 1] = (g * light_mult).clamp(0.0, 255.0) as u8;
                row[idx + 2] = (b * light_mult).clamp(0.0, 255.0) as u8;
            }
        });
}
