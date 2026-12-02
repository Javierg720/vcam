//! Background render-pipeline daemon (`vcamd`) orchestrating Stages 1 -> 7,
//! shared-memory control plane, synchronous IPC mode switching, atomic RAM preview,
//! and render-before-sleep zero-drift 30.000fps delivery at 1920x1080.

use crate::device::{discover_device, runtime_dir, setup_paired_mic, teardown_paired_mic};
use crate::ipc::{
    send_ipc_cmd, IpcServer, VcamIpcReq, VcamIpcResp, VCAM_IPC_MAGIC, VCAM_IPC_RELOAD_SOURCE,
    VCAM_IPC_SET_FPS, VCAM_IPC_SWITCH_MODE,
};
use crate::pipeline::encoder::{jfi_yuyv_to_rgb24, FrameEncoder};
use crate::pipeline::optics::{GpuRenderer, OpticsModel, OpticsParams};
use crate::pipeline::pacer::{clock_monotonic_ns, Pacer};
use crate::pipeline::sensor::SensorModel;
use crate::pipeline::sink::V4l2Sink;
use crate::pipeline::source::{scale_rgb24_lanczos3_into, FitMode, FrameSource};
use crate::pipeline::temporal::TemporalModel;
use crate::profile::{fourcc_str, DeviceProfile};
use crate::shm::{materialize_virtual_sysfs, ShmHandle, VCAM_SHM_PATH};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError, TrySendError};
use std::sync::Arc;
use std::time::Duration;

static SHUTDOWN_FLAG: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_sigterm(_sig: libc::c_int) {
    SHUTDOWN_FLAG.store(true, Ordering::SeqCst);
}

fn default_fit() -> String {
    "document".to_string()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SourceRequest {
    pub source: String,
    #[serde(default = "default_fit")]
    pub fit: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RuntimeState {
    pub pid: u32,
    pub profile_id: String,
    pub profile_path: String,
    pub display_name: String,
    pub vid: String,
    pub pid_hex: String,
    pub dev_path: String,
    pub stable_path: String,
    pub video_nr: i32,
    pub backend: String,
    pub shm_path: String,
    pub sock_path: String,
    pub sysfs_root: String,
    pub pipewire_modules: Vec<u32>,
    pub source: String,
    #[serde(default = "default_fit")]
    pub fit: String,
    #[serde(default)]
    pub src_width: u32,
    #[serde(default)]
    pub src_height: u32,
    #[serde(default)]
    pub orig_width: u32,
    #[serde(default)]
    pub orig_height: u32,
}

pub fn state_file_path() -> PathBuf {
    runtime_dir().join("state.json")
}

pub fn source_req_path() -> PathBuf {
    runtime_dir().join("source_request.json")
}

pub fn source_err_path() -> PathBuf {
    runtime_dir().join("source_error.txt")
}

pub fn preview_jpeg_path() -> PathBuf {
    runtime_dir().join("preview.jpg")
}

fn write_preview_jpeg(
    rt_dir: &Path,
    out_rgb: &[u8],
    width: u32,
    height: u32,
    pixfmt: u32,
    encoded: &[u8],
    scratch: &mut Vec<u8>,
) {
    let tmp_path = rt_dir.join("preview.jpg.tmp");
    let final_path = rt_dir.join("preview.jpg");
    let bytes: &[u8] = if pixfmt == crate::profile::FOURCC_MJPG && !encoded.is_empty() {
        encoded
    } else {
        scratch.clear();
        let mut jpeg = jpeg_encoder::Encoder::new(&mut *scratch, 82);
        jpeg.set_sampling_factor(jpeg_encoder::SamplingFactor::R_4_2_2);
        jpeg.set_progressive(false);
        if jpeg
            .encode(
                out_rgb,
                width as u16,
                height as u16,
                jpeg_encoder::ColorType::Rgb,
            )
            .is_err()
        {
            return;
        }
        scratch.as_slice()
    };
    if fs::write(&tmp_path, bytes).is_ok() {
        let _ = fs::rename(&tmp_path, &final_path);
    }
}

pub fn request_source_reload(source: &str, fit: &str) -> Result<RuntimeState, String> {
    let st = load_runtime_state().ok_or("vcam is not running")?;
    if !is_pid_alive(st.pid) {
        return Err("vcam daemon is not alive".into());
    }
    let req_doc = SourceRequest {
        source: source.to_string(),
        fit: FitMode::from_str(fit).as_str().to_string(),
    };
    let json = serde_json::to_string(&req_doc).map_err(|e| e.to_string())?;
    let _ = fs::remove_file(source_err_path());
    fs::write(source_req_path(), json).map_err(|e| format!("write source_request: {e}"))?;

    let ipc_req = VcamIpcReq {
        magic: VCAM_IPC_MAGIC,
        op: VCAM_IPC_RELOAD_SOURCE,
        pixfmt: 0,
        width: 0,
        height: 0,
        fps: 0,
        cid: 0,
        val: 0,
    };
    let resp = send_ipc_cmd(Path::new(&st.sock_path), &ipc_req)?;
    if resp.status != 0 {
        let err_detail = fs::read_to_string(source_err_path())
            .unwrap_or_else(|_| format!("daemon rejected source (status {})", resp.status));
        return Err(err_detail);
    }
    load_runtime_state().ok_or_else(|| "failed to reload state.json".into())
}

pub fn load_runtime_state() -> Option<RuntimeState> {
    let raw = fs::read_to_string(state_file_path()).ok()?;
    serde_json::from_str(&raw).ok()
}

pub fn is_pid_alive(pid: u32) -> bool {
    if pid == 0 {
        return false;
    }
    unsafe { libc::kill(pid as libc::pid_t, 0) == 0 }
}

struct FrameWorkspace {
    src_scratch: Vec<u8>,
    yuyv_jfi: Vec<u8>,
    render_rgb: Vec<u8>,
    mode_rgb: Vec<u8>,
    lanczos_tmp: Vec<u8>,
    preview_rgb: Vec<u8>,
    encoded: Vec<u8>,
    preview_scratch: Vec<u8>,
    used_gpu: bool,
}

impl FrameWorkspace {
    fn new(native_w: u32, native_h: u32) -> Self {
        Self {
            src_scratch: Vec::new(),
            yuyv_jfi: vec![0u8; (native_w * native_h * 2) as usize],
            render_rgb: Vec::new(),
            mode_rgb: Vec::new(),
            lanczos_tmp: Vec::new(),
            preview_rgb: Vec::new(),
            encoded: Vec::with_capacity((native_w * native_h * 2) as usize),
            preview_scratch: Vec::with_capacity(256 * 1024),
            used_gpu: false,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn render_and_encode_frame(
    gpu: &mut Option<GpuRenderer>,
    optics: &mut OpticsModel,
    encoder: &mut FrameEncoder,
    src_rgb: &[u8],
    src_w: u32,
    src_h: u32,
    src_gen: u64,
    native_w: u32,
    native_h: u32,
    out_w: u32,
    out_h: u32,
    pixfmt: u32,
    fpn_q7: &[i8],
    pedestal: f32,
    frame_seed: u64,
    opt_params: &OpticsParams,
    rs_dx: &[f32],
    rs_dy: &[f32],
    ws: &mut FrameWorkspace,
) -> Result<(bool, u64, u64), String> {
    let t0 = clock_monotonic_ns();
    if (out_w & 1) == 0 {
        if let Some(ref mut g) = gpu {
            if g.render_jfi_yuyv(
                src_rgb,
                src_w,
                src_h,
                src_gen,
                out_w,
                out_h,
                pedestal,
                frame_seed,
                opt_params,
                rs_dx,
                rs_dy,
                &mut ws.yuyv_jfi,
            ) {
                let t1 = clock_monotonic_ns();
                let is_key = encoder.encode_jfi_yuyv(
                    &ws.yuyv_jfi,
                    out_w,
                    out_h,
                    pixfmt,
                    &mut ws.encoded,
                )?;
                let t2 = clock_monotonic_ns();
                ws.used_gpu = true;
                return Ok((is_key, (t1 - t0).max(0) as u64, (t2 - t1).max(0) as u64));
            }
        }
    }

    // CPU SIMD fallback (always renders internally at native 1920x1080, Lanczos-3 scales only on mode probe)
    optics.render_fused_rgb24(
        src_rgb,
        src_w,
        src_h,
        src_gen,
        Some(fpn_q7),
        pedestal,
        frame_seed,
        opt_params,
        rs_dx,
        rs_dy,
        &mut ws.render_rgb,
    );
    let enc_src: &[u8] = if out_w == native_w && out_h == native_h {
        &ws.render_rgb
    } else {
        scale_rgb24_lanczos3_into(
            &ws.render_rgb,
            native_w,
            native_h,
            &mut ws.mode_rgb,
            &mut ws.lanczos_tmp,
            out_w,
            out_h,
        );
        &ws.mode_rgb
    };
    let t1 = clock_monotonic_ns();
    let is_key = encoder.encode(enc_src, out_w, out_h, pixfmt, &mut ws.encoded)?;
    let t2 = clock_monotonic_ns();
    ws.used_gpu = false;
    Ok((is_key, (t1 - t0).max(0) as u64, (t2 - t1).max(0) as u64))
}

fn write_preview_from_ws(
    rt_dir: &Path,
    native_w: u32,
    native_h: u32,
    out_w: u32,
    out_h: u32,
    pixfmt: u32,
    ws: &mut FrameWorkspace,
) {
    if pixfmt == crate::profile::FOURCC_MJPG && !ws.encoded.is_empty() {
        write_preview_jpeg(
            rt_dir,
            &[],
            out_w,
            out_h,
            pixfmt,
            &ws.encoded,
            &mut ws.preview_scratch,
        );
        return;
    }
    let rgb_slice: &[u8] = if ws.used_gpu {
        jfi_yuyv_to_rgb24(&ws.yuyv_jfi, out_w, out_h, &mut ws.preview_rgb);
        &ws.preview_rgb
    } else if out_w == native_w && out_h == native_h {
        &ws.render_rgb
    } else {
        &ws.mode_rgb
    };
    write_preview_jpeg(
        rt_dir,
        rgb_slice,
        out_w,
        out_h,
        pixfmt,
        &ws.encoded,
        &mut ws.preview_scratch,
    );
}

struct PreparedFrame {
    buf: Vec<u8>,
    is_key: bool,
}

enum PacerCmd {
    SwitchMode {
        pixfmt: u32,
        width: u32,
        height: u32,
        fps: u32,
        prime_buf: Vec<u8>,
        prime_key: bool,
        reply: mpsc::SyncSender<(i32, u32, u32, u32, u32)>,
    },
    SetFps {
        fps: u32,
        reply: mpsc::SyncSender<i32>,
    },
}

#[allow(clippy::too_many_arguments)]
fn drain_ipc_commands(
    ipc: &IpcServer,
    root: &Path,
    rt_dir: &Path,
    native_w: u32,
    native_h: u32,
    cur_pixfmt: &mut u32,
    cur_w: &mut u32,
    cur_h: &mut u32,
    cur_fps: &mut u32,
    state: &mut RuntimeState,
    shm: &ShmHandle,
    source: &mut FrameSource,
    sensor: &mut SensorModel,
    gpu: &mut Option<GpuRenderer>,
    optics: &mut OpticsModel,
    temporal: &mut TemporalModel,
    encoder: &mut FrameEncoder,
    ws: &mut FrameWorkspace,
    pacer_cmd_tx: &mpsc::Sender<PacerCmd>,
    pacer_cmd_pending: &AtomicBool,
    free_rx: &mpsc::Receiver<Vec<u8>>,
) -> bool {
    let mut mode_changed = false;
    while let Some(cmd) = ipc.try_recv() {
        match cmd.req.op {
            VCAM_IPC_SWITCH_MODE => {
                let target_fps = if cmd.req.fps > 0 {
                    cmd.req.fps
                } else {
                    *cur_fps
                };
                eprintln!(
                    "[vcam:daemon] mode switch -> {}x{}@{} ({})",
                    cmd.req.width,
                    cmd.req.height,
                    target_fps,
                    fourcc_str(cmd.req.pixfmt)
                );
                // Render prime frame in requested mode before switching sink
                if gpu.is_some() {
                    temporal.set_camera_viewport(cmd.req.width, cmd.req.height);
                }
                let src_w = source.width;
                let src_h = source.height;
                let (src_slice, src_gen) = source.sample_borrow(0.0, &mut ws.src_scratch);
                let op = temporal.step(
                    src_slice,
                    src_w,
                    src_h,
                    native_w,
                    native_h,
                    1.0 / target_fps as f32,
                    Some(shm),
                );
                let fseed = sensor.next_frame_seed(
                    temporal.prev_luma,
                    temporal.manual_iso_multiplier(),
                );
                let src_ref = unsafe {
                    std::slice::from_raw_parts(src_slice.as_ptr(), src_slice.len())
                };
                let prime_key = match render_and_encode_frame(
                    gpu,
                    optics,
                    encoder,
                    src_ref,
                    src_w,
                    src_h,
                    src_gen,
                    native_w,
                    native_h,
                    cmd.req.width,
                    cmd.req.height,
                    cmd.req.pixfmt,
                    &sensor.fpn_q7,
                    sensor.spec.black_pedestal,
                    fseed,
                    &op,
                    &temporal.rs_dx,
                    &temporal.rs_dy,
                    ws,
                ) {
                    Ok((k, _, _)) => k,
                    Err(_) => true,
                };
                let mut prime_buf = free_rx
                    .try_recv()
                    .unwrap_or_else(|_| Vec::with_capacity(ws.encoded.len().max(256 * 1024)));
                prime_buf.clear();
                prime_buf.extend_from_slice(&ws.encoded);

                let (rep_tx, rep_rx) = mpsc::sync_channel(1);
                pacer_cmd_pending.store(true, Ordering::Release);
                let send_ok = pacer_cmd_tx
                    .send(PacerCmd::SwitchMode {
                        pixfmt: cmd.req.pixfmt,
                        width: cmd.req.width,
                        height: cmd.req.height,
                        fps: target_fps,
                        prime_buf,
                        prime_key,
                        reply: rep_tx,
                    })
                    .is_ok();
                let (status, out_fmt, out_w, out_h, out_fps) = if send_ok {
                    rep_rx.recv().unwrap_or((-libc::EIO, *cur_pixfmt, *cur_w, *cur_h, *cur_fps))
                } else {
                    pacer_cmd_pending.store(false, Ordering::Release);
                    (-libc::EIO, *cur_pixfmt, *cur_w, *cur_h, *cur_fps)
                };
                if status == 0 {
                    *cur_pixfmt = out_fmt;
                    *cur_w = out_w;
                    *cur_h = out_h;
                    *cur_fps = out_fps;
                    if gpu.is_some() {
                        temporal.set_camera_viewport(out_w, out_h);
                    }
                    source.set_output_fps(out_fps);
                    shm.set_active_mode(out_fmt, out_w, out_h, out_fps);
                    write_preview_from_ws(rt_dir, native_w, native_h, out_w, out_h, out_fmt, ws);
                    mode_changed = true;
                } else if gpu.is_some() {
                    temporal.set_camera_viewport(*cur_w, *cur_h);
                }
                let _ = cmd.reply.send(VcamIpcResp {
                    magic: VCAM_IPC_MAGIC,
                    status,
                    pixfmt: *cur_pixfmt,
                    width: *cur_w,
                    height: *cur_h,
                    fps: *cur_fps,
                });
            }
            VCAM_IPC_SET_FPS => {
                let fps = cmd.req.fps.max(1);
                let (rep_tx, rep_rx) = mpsc::sync_channel(1);
                pacer_cmd_pending.store(true, Ordering::Release);
                if pacer_cmd_tx
                    .send(PacerCmd::SetFps { fps, reply: rep_tx })
                    .is_ok()
                {
                    let _ = rep_rx.recv();
                } else {
                    pacer_cmd_pending.store(false, Ordering::Release);
                }
                *cur_fps = fps;
                source.set_output_fps(fps);
                shm.set_active_mode(*cur_pixfmt, *cur_w, *cur_h, fps);
                eprintln!("[vcam:daemon] fps switch -> {fps} fps");
                let _ = cmd.reply.send(VcamIpcResp {
                    magic: VCAM_IPC_MAGIC,
                    status: 0,
                    pixfmt: *cur_pixfmt,
                    width: *cur_w,
                    height: *cur_h,
                    fps,
                });
            }
            VCAM_IPC_RELOAD_SOURCE => {
                let status = match fs::read_to_string(source_req_path())
                    .map_err(|e| format!("read source_request.json: {e}"))
                    .and_then(|s| {
                        serde_json::from_str::<SourceRequest>(&s).map_err(|e| e.to_string())
                    })
                    .and_then(|req| {
                        let fit = FitMode::from_str(&req.fit);
                        let new_src = FrameSource::open_with_fit(
                            Some(&req.source),
                            native_w,
                            native_h,
                            *cur_fps,
                            fit,
                        )?;
                        Ok((new_src, req.source, fit))
                    }) {
                    Ok((new_src, src_str, fit)) => {
                        let next_source = if src_str.is_empty() {
                            "synthetic://office".to_string()
                        } else {
                            src_str
                        };
                        if next_source != state.source {
                            let _ = shm.set_control(crate::pipeline::temporal::CID_PAN_ABS, 0);
                            let _ = shm.set_control(crate::pipeline::temporal::CID_TILT_ABS, 0);
                            let _ = shm.set_control(crate::pipeline::temporal::CID_ZOOM_ABS, 100);
                        }
                        optics.set_source_size(new_src.width, new_src.height);
                        *source = new_src;
                        temporal.set_source_fit(fit);
                        temporal.notify_source_changed();
                        state.source = next_source;
                        state.fit = fit.as_str().to_string();
                        state.src_width = source.width;
                        state.src_height = source.height;
                        let (ow, oh) = source.orig_dims.unwrap_or((source.width, source.height));
                        state.orig_width = ow;
                        state.orig_height = oh;
                        if let Ok(sj) = serde_json::to_string_pretty(state) {
                            let _ = fs::write(state_file_path(), sj);
                        }
                        let last_src_dir = root.join("var");
                        let _ = fs::create_dir_all(&last_src_dir);
                        let persist = SourceRequest {
                            source: state.source.clone(),
                            fit: state.fit.clone(),
                        };
                        if let Ok(pj) = serde_json::to_string_pretty(&persist) {
                            let _ = fs::write(last_src_dir.join("last_source.json"), pj);
                        }
                        eprintln!(
                            "[vcam:daemon] hot-swapped source -> '{}' (fit={}, canvas={}x{})",
                            state.source, state.fit, source.width, source.height
                        );
                        0
                    }
                    Err(e) => {
                        eprintln!("[vcam:daemon] source hot-swap failed: {e}");
                        let _ = fs::write(source_err_path(), &e);
                        -libc::EINVAL
                    }
                };
                let _ = cmd.reply.send(VcamIpcResp {
                    magic: VCAM_IPC_MAGIC,
                    status,
                    pixfmt: *cur_pixfmt,
                    width: *cur_w,
                    height: *cur_h,
                    fps: *cur_fps,
                });
            }
            _ => {
                let _ = cmd.reply.send(VcamIpcResp {
                    magic: VCAM_IPC_MAGIC,
                    status: 0,
                    pixfmt: *cur_pixfmt,
                    width: *cur_w,
                    height: *cur_h,
                    fps: *cur_fps,
                });
            }
        }
    }
    mode_changed
}

pub fn run_daemon(
    root: &Path,
    profile_path: &Path,
    source_spec: Option<&str>,
    override_dev: Option<&Path>,
    no_mic: bool,
) -> Result<(), String> {
    std::env::set_var("VCAM_INTERNAL_RAW", "1");

    SHUTDOWN_FLAG.store(false, Ordering::SeqCst);
    unsafe {
        libc::signal(
            libc::SIGTERM,
            handle_sigterm as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGINT,
            handle_sigterm as *const () as libc::sighandler_t,
        );
    }

    let profile = DeviceProfile::load(profile_path)?;
    let rt_dir = runtime_dir();
    fs::create_dir_all(&rt_dir)
        .map_err(|e| format!("create runtime dir {}: {e}", rt_dir.display()))?;

    let dev = discover_device(&profile, override_dev, &rt_dir)?;
    let sysfs_root = rt_dir.join("sysfs").join(format!("video{}", dev.video_nr));
    let sock_path = rt_dir.join("ctrl.sock");

    materialize_virtual_sysfs(
        &sysfs_root,
        &profile,
        dev.dev_major,
        dev.dev_minor,
        dev.video_nr,
    )?;

    let init_pixfmt = profile.default_fourcc();
    let native_w = profile.native_mode.width;
    let native_h = profile.native_mode.height;
    let init_fps = profile.native_mode.fps;

    let shm = ShmHandle::create(
        VCAM_SHM_PATH,
        &profile,
        &dev.dev_path,
        dev.dev_major,
        dev.dev_minor,
        dev.video_nr,
        &sysfs_root,
        &sock_path,
        init_pixfmt,
        native_w,
        native_h,
        init_fps,
    )?;

    let ipc = IpcServer::bind(&sock_path)?;

    eprintln!(
        "[vcam:daemon] starting profile='{}' ({}:{}) on {} (stable={})",
        profile.id,
        profile.vid,
        profile.pid,
        dev.dev_path.display(),
        dev.stable_path.display()
    );

    // Stage 1: Source (never internally downscales below source size or 1920x1080)
    let mut source = FrameSource::open(source_spec, native_w, native_h, init_fps)?;
    // Stage 2: Sensor Model (persisted FPN at native 1920x1080)
    let mut sensor = SensorModel::load_or_create(root, &profile)?;
    // Stage 3a: Headless GLES 3.2 GPU Renderer (Radeon Vega 10 via surfaceless Mesa EGL)
    let mut gpu = GpuRenderer::try_new(
        native_w,
        native_h,
        &sensor.fpn_q7,
        native_w,
        native_h,
        profile.optics.clone(),
    );
    // Stage 3b: CPU SIMD Optics fallback
    let mut optics = OpticsModel::new(
        source.width,
        source.height,
        native_w,
        native_h,
        profile.optics.clone(),
    );
    // Stage 4: Temporal Model (3D homography, luma drift, focus breathing/refocus, sheen, grain)
    let mut temporal = TemporalModel::new(&profile);
    temporal.set_source_fit(source.fit);
    if gpu.is_some() {
        temporal.set_camera_viewport(native_w, native_h);
    }
    // Stage 5: Monotonic Pacer (drift-free 30.000fps)
    let pacer = Pacer::new(init_fps, profile.pacer.clone());
    // Stage 6: Parallel Multi-Slice Explicit AVX2 Encoder
    let mut encoder = FrameEncoder::new(profile.encoder.clone());
    // Stage 7: V4L2 Sink
    let mut sink = V4l2Sink::open(&dev.dev_path, init_pixfmt, native_w, native_h, init_fps)?;

    let pw_modules = if no_mic {
        Vec::new()
    } else {
        setup_paired_mic(&profile)
    };

    let (init_ow, init_oh) = source.orig_dims.unwrap_or((source.width, source.height));
    let mut state = RuntimeState {
        pid: std::process::id(),
        profile_id: profile.id.clone(),
        profile_path: profile_path.to_string_lossy().into_owned(),
        display_name: profile.display_name.clone(),
        vid: profile.vid.clone(),
        pid_hex: profile.pid.clone(),
        dev_path: dev.dev_path.to_string_lossy().into_owned(),
        stable_path: dev.stable_path.to_string_lossy().into_owned(),
        video_nr: dev.video_nr,
        backend: dev.backend.clone(),
        shm_path: VCAM_SHM_PATH.to_string(),
        sock_path: sock_path.to_string_lossy().into_owned(),
        sysfs_root: sysfs_root.to_string_lossy().into_owned(),
        pipewire_modules: pw_modules.clone(),
        source: source_spec.unwrap_or("synthetic://office").to_string(),
        fit: source.fit.as_str().to_string(),
        src_width: source.width,
        src_height: source.height,
        orig_width: init_ow,
        orig_height: init_oh,
    };
    let state_json = serde_json::to_string_pretty(&state).map_err(|e| e.to_string())?;
    fs::write(state_file_path(), state_json).map_err(|e| format!("write state.json: {e}"))?;

    let mut cur_pixfmt = sink.pixfmt;
    let mut cur_w = sink.width;
    let mut cur_h = sink.height;
    let mut cur_fps = sink.fps;

    let mut ws = FrameWorkspace::new(native_w, native_h);

    // Bounded 4-frame cushion + recycled buffer pool absorbs occasional encode/OS spikes
    // without starving vcam-pacer or causing 100ms delivery stalls.
    let (ready_tx, ready_rx) = mpsc::sync_channel::<PreparedFrame>(4);
    let (free_tx, free_rx) = mpsc::sync_channel::<Vec<u8>>(8);
    for _ in 0..6 {
        let _ = free_tx.try_send(Vec::with_capacity((native_w * native_h * 2) as usize));
    }
    let (pacer_cmd_tx, pacer_cmd_rx) = mpsc::channel::<PacerCmd>();
    let pacer_cmd_pending = Arc::new(AtomicBool::new(false));
    let pacer_frames_written = Arc::new(AtomicU64::new(0));
    let pacer_bp_drops = Arc::new(AtomicU64::new(0));

    let mut sim_elapsed_sec = 0.0f64;

    // Push immediate prime frame so exclusive_caps=1 readers start immediately,
    // and pre-fill all 4 shock-absorber slots before spawning the pacer thread.
    for prime_idx in 0..5u32 {
        let src_w = source.width;
        let src_h = source.height;
        let dt_sec = 1.0f32 / cur_fps.max(1) as f32;
        sim_elapsed_sec += dt_sec as f64;
        let (src_slice, src_gen) = source.sample_borrow(sim_elapsed_sec, &mut ws.src_scratch);
        let opt_params = temporal.step(
            src_slice,
            src_w,
            src_h,
            native_w,
            native_h,
            dt_sec,
            Some(&shm),
        );
        let seed = sensor.next_frame_seed(temporal.prev_luma, temporal.manual_iso_multiplier());
        let src_ref = unsafe { std::slice::from_raw_parts(src_slice.as_ptr(), src_slice.len()) };
        if let Ok((is_key, _, _)) = render_and_encode_frame(
            &mut gpu,
            &mut optics,
            &mut encoder,
            src_ref,
            src_w,
            src_h,
            src_gen,
            native_w,
            native_h,
            cur_w,
            cur_h,
            cur_pixfmt,
            &sensor.fpn_q7,
            sensor.spec.black_pedestal,
            seed,
            &opt_params,
            &temporal.rs_dx,
            &temporal.rs_dy,
            &mut ws,
        ) {
            if prime_idx == 0 {
                let now_ns = clock_monotonic_ns();
                let _ = sink.write_frame(
                    &ws.encoded,
                    now_ns / 1_000_000_000,
                    (now_ns % 1_000_000_000) / 1_000,
                    is_key,
                );
                pacer_frames_written.store(sink.frames_written, Ordering::Relaxed);
                write_preview_from_ws(&rt_dir, native_w, native_h, cur_w, cur_h, cur_pixfmt, &mut ws);
            } else {
                let mut buf = free_rx
                    .try_recv()
                    .unwrap_or_else(|_| Vec::with_capacity(ws.encoded.len().max(256 * 1024)));
                buf.clear();
                buf.extend_from_slice(&ws.encoded);
                let _ = ready_tx.try_send(PreparedFrame { buf, is_key });
            }
        }
    }

    // Spawn dedicated zero-jitter Stage 5 + Stage 7 pacer/sink thread
    let pacer_free_tx = free_tx.clone();
    let pacer_pending_c = pacer_cmd_pending.clone();
    let pacer_written_c = pacer_frames_written.clone();
    let pacer_drops_c = pacer_bp_drops.clone();
    let pacer_init_fps = cur_fps;
    let pacer_thread = std::thread::Builder::new()
        .name("vcam-pacer".into())
        .spawn(move || {
            let mut pacer = pacer;
            let mut sink = sink;
            pacer.set_target_fps(pacer_init_fps);

            while !SHUTDOWN_FLAG.load(Ordering::Acquire) {
                while let Ok(pcmd) = pacer_cmd_rx.try_recv() {
                    match pcmd {
                        PacerCmd::SwitchMode {
                            pixfmt,
                            width,
                            height,
                            fps,
                            mut prime_buf,
                            prime_key,
                            reply,
                        } => {
                            while let Ok(mut stale) = ready_rx.try_recv() {
                                stale.buf.clear();
                                let _ = pacer_free_tx.try_send(stale.buf);
                            }
                            let status = match sink.reconfigure(pixfmt, width, height, fps) {
                                Ok(()) => {
                                    pacer.set_target_fps(fps);
                                    let ns = clock_monotonic_ns();
                                    let _ = sink.write_frame(
                                        &prime_buf,
                                        ns / 1_000_000_000,
                                        (ns % 1_000_000_000) / 1_000,
                                        prime_key,
                                    );
                                    pacer.record_qbuf_completed();
                                    pacer_written_c.store(sink.frames_written, Ordering::Relaxed);
                                    pacer_drops_c.store(sink.backpressure_drops, Ordering::Relaxed);
                                    0
                                }
                                Err(e) => {
                                    eprintln!("[vcam:daemon] mode switch failed: {e}");
                                    -libc::EINVAL
                                }
                            };
                            prime_buf.clear();
                            let _ = pacer_free_tx.try_send(prime_buf);
                            pacer_pending_c.store(false, Ordering::Release);
                            let _ = reply.send((status, sink.pixfmt, sink.width, sink.height, sink.fps));
                        }
                        PacerCmd::SetFps { fps, reply } => {
                            let _ = sink.set_fps(fps);
                            pacer.set_target_fps(fps);
                            pacer_pending_c.store(false, Ordering::Release);
                            let _ = reply.send(0);
                        }
                    }
                }

                let frame = match ready_rx.recv_timeout(Duration::from_millis(10)) {
                    Ok(f) => f,
                    Err(RecvTimeoutError::Timeout) => continue,
                    Err(RecvTimeoutError::Disconnected) => break,
                };

                let tick = pacer.wait_scheduled();
                if SHUTDOWN_FLAG.load(Ordering::Acquire) {
                    let mut b = frame.buf;
                    b.clear();
                    let _ = pacer_free_tx.try_send(b);
                    break;
                }

                // Skip stale frame if a synchronous mode switch arrived while sleeping
                if tick.emit && !pacer_pending_c.load(Ordering::Acquire) {
                    if let Err(e) =
                        sink.write_frame(&frame.buf, tick.ts_sec, tick.ts_usec, frame.is_key)
                    {
                        eprintln!("[vcam:sink] write error: {e}");
                    } else {
                        pacer.record_qbuf_completed();
                    }
                    pacer_written_c.store(sink.frames_written, Ordering::Relaxed);
                    pacer_drops_c.store(sink.backpressure_drops, Ordering::Relaxed);
                }

                let mut b = frame.buf;
                b.clear();
                let _ = pacer_free_tx.try_send(b);
            }
            drop(sink);
        })
        .map_err(|e| format!("spawn vcam-pacer thread: {e}"))?;

    eprintln!(
        "[vcam:daemon] READY pid={} dev={} render={} internal={}x{} output={}x{}@{}({})",
        std::process::id(),
        dev.dev_path.display(),
        if gpu.is_some() { "gpu-gles3" } else { "cpu-avx2" },
        native_w,
        native_h,
        cur_w,
        cur_h,
        cur_fps,
        fourcc_str(cur_pixfmt)
    );

    let mut produced_frames = 0u64;
    let mut last_log_frames = 0u64;
    let mut render_ns_sum = 0u64;
    let mut render_ns_max = 0u64;
    let mut stage_gpu_ns_sum = 0u64;
    let mut stage_enc_ns_sum = 0u64;
    let mut render_ns_cnt = 0u64;
    let mut ae_fps_cand: u32 = cur_fps;
    let mut ae_fps_hold: u32 = 0;
    let mut requested_fps: u32 = cur_fps;
    let mut last_ctrl_seq: u64 = shm.ctrl_seq();
    let mut fast_preview_frames: u32 = 0;

    while !SHUTDOWN_FLAG.load(Ordering::Acquire) {
        let prev_fps_ipc = cur_fps;
        // 1. Handle any pending synchronous IPC mode/fps/source switch commands
        let _ = drain_ipc_commands(
            &ipc,
            root,
            &rt_dir,
            native_w,
            native_h,
            &mut cur_pixfmt,
            &mut cur_w,
            &mut cur_h,
            &mut cur_fps,
            &mut state,
            &shm,
            &mut source,
            &mut sensor,
            &mut gpu,
            &mut optics,
            &mut temporal,
            &mut encoder,
            &mut ws,
            &pacer_cmd_tx,
            &pacer_cmd_pending,
            &free_rx,
        );
        if cur_fps != prev_fps_ipc {
            requested_fps = cur_fps;
        }

        let dt_sec = 1.0f32 / cur_fps.max(1) as f32;
        sim_elapsed_sec += dt_sec as f64;
        let t_render_start = clock_monotonic_ns();

        // Stage 1: Zero-copy source borrow (0.00ms for StaticImage, fixed phase accumulator for video)
        let src_w = source.width;
        let src_h = source.height;
        let (src_slice, src_gen) = source.sample_borrow(sim_elapsed_sec, &mut ws.src_scratch);

        // Stage 4a: Update 3D homography, luma drift, focus breathing/refocus, sheen, grain sigma & controls
        let opt_params = temporal.step(
            src_slice,
            src_w,
            src_h,
            native_w,
            native_h,
            dt_sec,
            Some(&shm),
        );

        // Stage 2 + 3 + 4b + 6: Headless Radeon Vega 10 GLES 3.2 Render + Parallel AVX2 MJPEG Encode
        let frame_seed =
            sensor.next_frame_seed(temporal.prev_luma, temporal.manual_iso_multiplier());
        let src_ref = unsafe { std::slice::from_raw_parts(src_slice.as_ptr(), src_slice.len()) };
        let (is_key, stage_gpu_ns, stage_enc_ns) = match render_and_encode_frame(
            &mut gpu,
            &mut optics,
            &mut encoder,
            src_ref,
            src_w,
            src_h,
            src_gen,
            native_w,
            native_h,
            cur_w,
            cur_h,
            cur_pixfmt,
            &sensor.fpn_q7,
            sensor.spec.black_pedestal,
            frame_seed,
            &opt_params,
            &temporal.rs_dx,
            &temporal.rs_dy,
            &mut ws,
        ) {
            Ok(res) => res,
            Err(e) => {
                eprintln!("[vcam:encoder] error: {e}");
                std::thread::sleep(Duration::from_millis(5));
                continue;
            }
        };

        // R3+R4: Wire continuous AE output into the same dynamic-framerate ladder as direct V4L2 writes
        if temporal.ctrls.exposure_auto == 3 && temporal.ctrls.exposure_dyn_fps {
            if let Some(m) = profile.modes.iter().find(|m| m.width == cur_w && m.height == cur_h) {
                let desired_exp = temporal.ae_desired_exposure_units.ceil() as i32;
                let mut best_fps = 0u32;
                let mut min_fps = u32::MAX;
                let fps_list = if cur_pixfmt == crate::profile::FOURCC_YUYV {
                    m.yuyv_fps.as_ref().unwrap_or(&m.fps)
                } else {
                    &m.fps
                };
                for &f in fps_list {
                    if f == 0 || f > requested_fps { continue; }
                    if f < min_fps { min_fps = f; }
                    let f_max = crate::pipeline::temporal::max_exposure_units(f);
                    let req = if f > cur_fps { desired_exp + 15 } else { desired_exp };
                    if f_max >= req && f > best_fps {
                        best_fps = f;
                    }
                }
                let target_fps = if best_fps > 0 { best_fps } else if min_fps < u32::MAX { min_fps } else { cur_fps };
                if target_fps != cur_fps {
                    if target_fps == ae_fps_cand {
                        ae_fps_hold = ae_fps_hold.saturating_add(1);
                    } else {
                        ae_fps_cand = target_fps;
                        ae_fps_hold = 1;
                    }
                    if ae_fps_hold >= 8 {
                        ae_fps_hold = 0;
                        let (rtx, rrx) = mpsc::sync_channel(1);
                        pacer_cmd_pending.store(true, Ordering::Release);
                        let _ = pacer_cmd_tx.send(PacerCmd::SetFps { fps: target_fps, reply: rtx });
                        let _ = rrx.recv_timeout(Duration::from_millis(500));
                        cur_fps = target_fps;
                        shm.set_active_mode(cur_pixfmt, cur_w, cur_h, cur_fps);
                        source.set_output_fps(cur_fps);
                        eprintln!(
                            "[vcam:daemon] AE dynamic fps -> {} fps (desired_exp={})",
                            cur_fps, desired_exp
                        );
                    }
                } else {
                    ae_fps_cand = cur_fps;
                    ae_fps_hold = 0;
                }
            }
        } else {
            ae_fps_cand = cur_fps;
            ae_fps_hold = 0;
        }

        let render_ns = (clock_monotonic_ns() - t_render_start).max(0) as u64;
        render_ns_sum += render_ns;
        stage_gpu_ns_sum += stage_gpu_ns;
        stage_enc_ns_sum += stage_enc_ns;
        if render_ns > render_ns_max {
            render_ns_max = render_ns;
        }
        render_ns_cnt += 1;
        produced_frames += 1;

        // Swap ws.encoded with a recycled free buffer (zero copy, zero malloc!)
        let mut out_buf = free_rx
            .try_recv()
            .unwrap_or_else(|_| Vec::with_capacity(ws.encoded.len().max(256 * 1024)));
        std::mem::swap(&mut out_buf, &mut ws.encoded);

        // Update atomic tmpfs RAM preview: 15fps while user actively drags PTZ/controls, 3fps idle
        let cur_cseq = shm.ctrl_seq();
        if cur_cseq != last_ctrl_seq {
            last_ctrl_seq = cur_cseq;
            fast_preview_frames = 12;
        }
        let emit_preview = if cur_pixfmt == crate::profile::FOURCC_MJPG && fast_preview_frames > 0 {
            fast_preview_frames -= 1;
            produced_frames % 2 == 0
        } else {
            produced_frames % 10 == 0
        };
        if emit_preview {
            if cur_pixfmt == crate::profile::FOURCC_MJPG && !out_buf.is_empty() {
                write_preview_jpeg(
                    &rt_dir,
                    &[],
                    cur_w,
                    cur_h,
                    cur_pixfmt,
                    &out_buf,
                    &mut ws.preview_scratch,
                );
            } else {
                write_preview_from_ws(&rt_dir, native_w, native_h, cur_w, cur_h, cur_pixfmt, &mut ws);
            }
        }

        // Enqueue into the 2-frame cushion while keeping IPC mode switches responsive (<= 2ms)
        let mut pending = Some(PreparedFrame {
            buf: out_buf,
            is_key,
        });
        while let Some(frame) = pending.take() {
            if SHUTDOWN_FLAG.load(Ordering::Acquire) {
                let mut b = frame.buf;
                b.clear();
                let _ = free_tx.try_send(b);
                break;
            }
            let prev_fps_w = cur_fps;
            let switched_w = drain_ipc_commands(
                &ipc,
                root,
                &rt_dir,
                native_w,
                native_h,
                &mut cur_pixfmt,
                &mut cur_w,
                &mut cur_h,
                &mut cur_fps,
                &mut state,
                &shm,
                &mut source,
                &mut sensor,
                &mut gpu,
                &mut optics,
                &mut temporal,
                &mut encoder,
                &mut ws,
                &pacer_cmd_tx,
                &pacer_cmd_pending,
                &free_rx,
            );
            if cur_fps != prev_fps_w {
                requested_fps = cur_fps;
            }
            if switched_w {
                let mut b = frame.buf;
                b.clear();
                let _ = free_tx.try_send(b);
                break;
            }
            match ready_tx.try_send(frame) {
                Ok(()) => break,
                Err(TrySendError::Full(f)) => {
                    pending = Some(f);
                    std::thread::sleep(Duration::from_millis(2));
                }
                Err(TrySendError::Disconnected(_)) => break,
            }
        }

        if produced_frames - last_log_frames >= 150 {
            last_log_frames = produced_frames;
            let denom = render_ns_cnt.max(1) as f64 * 1_000_000.0;
            let mean_ms = render_ns_sum as f64 / denom;
            let gpu_ms = stage_gpu_ns_sum as f64 / denom;
            let enc_ms = stage_enc_ns_sum as f64 / denom;
            let max_ms = render_ns_max as f64 / 1_000_000.0;
            eprintln!(
                "[vcam:stats] written={} backend={} mode={}x{}@{} render_ms_mean={:.2} (gpu={:.2} enc={:.2}) render_ms_max={:.2} grain_sig={:.2} bp_drops={} key_int={}",
                pacer_frames_written.load(Ordering::Relaxed),
                if ws.used_gpu { "gpu" } else { "cpu" },
                cur_w,
                cur_h,
                cur_fps,
                mean_ms,
                gpu_ms,
                enc_ms,
                max_ms,
                temporal.last_grain_sigma,
                pacer_bp_drops.load(Ordering::Relaxed),
                encoder.last_key_interval
            );
            render_ns_sum = 0;
            stage_gpu_ns_sum = 0;
            stage_enc_ns_sum = 0;
            render_ns_max = 0;
            render_ns_cnt = 0;
        }
    }

    eprintln!("[vcam:daemon] shutting down cleanly...");
    drop(ready_tx);
    drop(pacer_cmd_tx);
    let _ = pacer_thread.join();
    teardown_paired_mic(&pw_modules);
    shm.deactivate();
    let _ = fs::remove_file(state_file_path());
    let _ = fs::remove_file(rt_dir.join("preview.jpg"));
    let _ = fs::remove_file(rt_dir.join("preview.jpg.tmp"));
    let _ = fs::remove_dir_all(&sysfs_root);
    let _ = fs::remove_file(
        &dev.stable_path
            .strip_prefix(&rt_dir)
            .map(|p| rt_dir.join(p))
            .unwrap_or_default(),
    );
    eprintln!("[vcam:daemon] stopped.");
    Ok(())
}
