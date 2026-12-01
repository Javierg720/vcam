//! Background render-pipeline daemon (`vcamd`) orchestrating Stages 1 -> 7,
//! shared-memory control plane, synchronous IPC mode switching, and clean teardown.

use crate::device::{
    discover_device, runtime_dir, setup_paired_mic, teardown_paired_mic,
};
use crate::ipc::{
    send_ipc_cmd, IpcServer, VcamIpcReq, VcamIpcResp, VCAM_IPC_MAGIC, VCAM_IPC_RELOAD_SOURCE,
    VCAM_IPC_SET_FPS, VCAM_IPC_SWITCH_MODE,
};
use crate::pipeline::encoder::FrameEncoder;
use crate::pipeline::optics::OpticsModel;
use crate::pipeline::pacer::Pacer;
use crate::pipeline::sensor::SensorModel;
use crate::pipeline::sink::V4l2Sink;
use crate::pipeline::source::{FitMode, FrameSource};
use crate::pipeline::temporal::TemporalModel;
use crate::profile::{fourcc_str, DeviceProfile};
use crate::shm::{materialize_virtual_sysfs, ShmHandle, VCAM_SHM_PATH};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};

static SHUTDOWN_FLAG: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_sigterm(_sig: libc::c_int) {
    SHUTDOWN_FLAG.store(true, Ordering::SeqCst);
}

fn default_fit() -> String {
    "cover".to_string()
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
        let mut jpeg = jpeg_encoder::Encoder::new(&mut *scratch, 80);
        jpeg.set_sampling_factor(jpeg_encoder::SamplingFactor::R_4_2_2);
        jpeg.set_progressive(false);
        if jpeg
            .encode(out_rgb, width as u16, height as u16, jpeg_encoder::ColorType::Rgb)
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

pub fn run_daemon(
    root: &Path,
    profile_path: &Path,
    source_spec: Option<&str>,
    override_dev: Option<&Path>,
    no_mic: bool,
) -> Result<(), String> {
    // Ensure vcamd accesses the raw kernel v4l2loopback fd even if LD_PRELOAD is set in env.
    std::env::set_var("VCAM_INTERNAL_RAW", "1");

    SHUTDOWN_FLAG.store(false, Ordering::SeqCst);
    unsafe {
        libc::signal(libc::SIGTERM, handle_sigterm as *const () as libc::sighandler_t);
        libc::signal(libc::SIGINT, handle_sigterm as *const () as libc::sighandler_t);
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
    let init_w = profile.native_mode.width;
    let init_h = profile.native_mode.height;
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
        init_w,
        init_h,
        init_fps,
    )?;

    let ipc = IpcServer::bind(&sock_path)?;

    // Initialize Pipeline Stages strictly in order 1 -> 7!
    eprintln!(
        "[vcam:daemon] starting profile='{}' ({}:{}) on {} (stable={})",
        profile.id,
        profile.vid,
        profile.pid,
        dev.dev_path.display(),
        dev.stable_path.display()
    );

    // Stage 1: Source
    let mut source = FrameSource::open(
        source_spec,
        profile.native_mode.width,
        profile.native_mode.height,
        profile.native_mode.fps,
    )?;

    // Stage 2: Sensor model (disk-persisted per-unit FPN + ISO shot noise + pedestal)
    let mut sensor = SensorModel::load_or_create(root, &profile)?;

    // Stage 3: Optics model (barrel, vignette, LCA, corner softness, PTZ)
    let mut optics = OpticsModel::new(
        profile.native_mode.width,
        profile.native_mode.height,
        init_w,
        init_h,
        profile.optics.clone(),
    );

    // Stage 4: Temporal model (rolling shutter, handheld jitter, 3A hunting/settling + controls)
    let mut temporal = TemporalModel::new(&profile);

    // Stage 5: Pacer (CLOCK_MONOTONIC, +-2% jitter, 0.3% drop probability)
    let mut pacer = Pacer::new(init_fps, profile.pacer.clone());

    // Stage 6: Encoder (MJPEG w/ randomized 15-30 keyframe refresh, raw YUY2)
    let mut encoder = FrameEncoder::new(profile.encoder.clone());

    // Stage 7: Sink (V4L2 OUTPUT MMAP honoring backpressure)
    let mut sink = V4l2Sink::open(&dev.dev_path, init_pixfmt, init_w, init_h, init_fps)?;

    // Pair virtual PipeWire microphone so browser shares groupId between camera & mic
    let pw_modules = if no_mic {
        Vec::new()
    } else {
        setup_paired_mic(&profile)
    };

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
        fit: "cover".to_string(),
    };
    let state_json = serde_json::to_string_pretty(&state).map_err(|e| e.to_string())?;
    fs::write(state_file_path(), state_json).map_err(|e| format!("write state.json: {e}"))?;

    let mut src_rgb = Vec::new();
    let mut sensor_f32 = Vec::new();
    let mut opt_f32 = Vec::new();
    let mut out_rgb = Vec::new();
    let mut encoded = Vec::with_capacity((init_w * init_h * 2) as usize);
    let mut preview_scratch: Vec<u8> = Vec::with_capacity(256 * 1024);

    // Emit one initial prime frame immediately so exclusive_caps=1 capture consumers can read right away
    source.sample_into(0.0, &mut src_rgb);
    let opt_params = temporal.step(&src_rgb, source.width, source.height, sink.height, 1.0 / init_fps as f32, Some(&shm));
    sensor.process(&src_rgb, temporal.manual_iso_multiplier(), &mut sensor_f32);
    optics.process(&sensor_f32, &opt_params, &temporal.rs_dx, &temporal.rs_dy, &mut opt_f32);
    temporal.apply_isp_to_rgb24(&opt_f32, sink.width, sink.height, &mut out_rgb);
    if let Ok(is_key) = encoder.encode(&out_rgb, sink.width, sink.height, sink.pixfmt, &mut encoded) {
        let now_ns = crate::pipeline::pacer::clock_monotonic_ns();
        let _ = sink.write_frame(&encoded, now_ns / 1_000_000_000, (now_ns % 1_000_000_000) / 1_000, is_key);
        write_preview_jpeg(&rt_dir, &out_rgb, sink.width, sink.height, sink.pixfmt, &encoded, &mut preview_scratch);
    }

    eprintln!(
        "[vcam:daemon] READY pid={} dev={} mode={}x{}@{}({})",
        std::process::id(),
        dev.dev_path.display(),
        sink.width,
        sink.height,
        sink.fps,
        fourcc_str(sink.pixfmt)
    );

    let mut last_log_ticks = 0u64;

    while !SHUTDOWN_FLAG.load(Ordering::Acquire) {
        // Handle any pending synchronous IPC mode/fps switch commands before sleeping/rendering
        while let Some(cmd) = ipc.try_recv() {
            match cmd.req.op {
                VCAM_IPC_SWITCH_MODE => {
                    let target_fps = if cmd.req.fps > 0 { cmd.req.fps } else { sink.fps };
                    eprintln!(
                        "[vcam:daemon] mode switch -> {}x{}@{} ({})",
                        cmd.req.width,
                        cmd.req.height,
                        target_fps,
                        fourcc_str(cmd.req.pixfmt)
                    );
                    let res = sink.reconfigure(cmd.req.pixfmt, cmd.req.width, cmd.req.height, target_fps);
                    let status = match res {
                        Ok(()) => {
                            optics.resize(cmd.req.width, cmd.req.height);
                            pacer.set_target_fps(target_fps);
                            shm.set_active_mode(cmd.req.pixfmt, cmd.req.width, cmd.req.height, target_fps);
                            // Push an immediate frame in the new mode so the new capture reader doesn't wait
                            source.sample_into(0.0, &mut src_rgb);
                            let op = temporal.step(&src_rgb, source.width, source.height, sink.height, 1.0 / target_fps as f32, Some(&shm));
                            sensor.process(&src_rgb, temporal.manual_iso_multiplier(), &mut sensor_f32);
                            optics.process(&sensor_f32, &op, &temporal.rs_dx, &temporal.rs_dy, &mut opt_f32);
                            temporal.apply_isp_to_rgb24(&opt_f32, sink.width, sink.height, &mut out_rgb);
                            if let Ok(is_key) = encoder.encode(&out_rgb, sink.width, sink.height, sink.pixfmt, &mut encoded) {
                                let ns = crate::pipeline::pacer::clock_monotonic_ns();
                                let _ = sink.write_frame(&encoded, ns / 1_000_000_000, (ns % 1_000_000_000) / 1_000, is_key);
                                write_preview_jpeg(&rt_dir, &out_rgb, sink.width, sink.height, sink.pixfmt, &encoded, &mut preview_scratch);
                            }
                            0
                        }
                        Err(e) => {
                            eprintln!("[vcam:daemon] mode switch failed: {e}");
                            -libc::EINVAL
                        }
                    };
                    let _ = cmd.reply.send(VcamIpcResp {
                        magic: VCAM_IPC_MAGIC,
                        status,
                        pixfmt: sink.pixfmt,
                        width: sink.width,
                        height: sink.height,
                        fps: sink.fps,
                    });
                }
                VCAM_IPC_SET_FPS => {
                    let fps = cmd.req.fps.max(1);
                    let _ = sink.set_fps(fps);
                    pacer.set_target_fps(fps);
                    shm.set_active_mode(sink.pixfmt, sink.width, sink.height, fps);
                    eprintln!("[vcam:daemon] fps switch -> {fps} fps");
                    let _ = cmd.reply.send(VcamIpcResp {
                        magic: VCAM_IPC_MAGIC,
                        status: 0,
                        pixfmt: sink.pixfmt,
                        width: sink.width,
                        height: sink.height,
                        fps,
                    });
                }
                VCAM_IPC_RELOAD_SOURCE => {
                    let status = match fs::read_to_string(source_req_path())
                        .map_err(|e| format!("read source_request.json: {e}"))
                        .and_then(|s| serde_json::from_str::<SourceRequest>(&s).map_err(|e| e.to_string()))
                        .and_then(|req| {
                            let fit = FitMode::from_str(&req.fit);
                            let new_src = FrameSource::open_with_fit(
                                Some(&req.source),
                                profile.native_mode.width,
                                profile.native_mode.height,
                                profile.native_mode.fps,
                                fit,
                            )?;
                            Ok((new_src, req.source, fit))
                        }) {
                        Ok((new_src, src_str, fit)) => {
                            source = new_src;
                            temporal.notify_source_changed();
                            state.source = if src_str.is_empty() {
                                "synthetic://office".to_string()
                            } else {
                                src_str
                            };
                            state.fit = fit.as_str().to_string();
                            if let Ok(sj) = serde_json::to_string_pretty(&state) {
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
                                "[vcam:daemon] hot-swapped source -> '{}' (fit={})",
                                state.source, state.fit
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
                        pixfmt: sink.pixfmt,
                        width: sink.width,
                        height: sink.height,
                        fps: sink.fps,
                    });
                }
                _ => {
                    let _ = cmd.reply.send(VcamIpcResp {
                        magic: VCAM_IPC_MAGIC,
                        status: 0,
                        pixfmt: sink.pixfmt,
                        width: sink.width,
                        height: sink.height,
                        fps: sink.fps,
                    });
                }
            }
        }

        // Stage 5: Monotonic pacer tick (+-2% jitter, 0.3% drop probability)
        let tick = pacer.wait_next(temporal.low_light_fps_scale());
        if SHUTDOWN_FLAG.load(Ordering::Acquire) {
            break;
        }
        if !tick.emit {
            continue;
        }

        // Stage 1: Sample source at monotonic elapsed_sec (decoupled from file cadence)
        source.sample_into(tick.elapsed_sec, &mut src_rgb);

        // Stage 4a: Update motion, rolling shutter, handheld jitter, 3A state machines & live controls
        let opt_params = temporal.step(
            &src_rgb,
            source.width,
            source.height,
            sink.height,
            tick.dt_sec,
            Some(&shm),
        );

        // Stage 2: Per-unit FPN + ISO-scaled dynamic shot noise + black-level pedestal
        sensor.process(&src_rgb, temporal.manual_iso_multiplier(), &mut sensor_f32);

        // Stage 3: Barrel distortion, radial vignette, LCA, corner softness, PTZ, rolling shutter, jitter
        optics.process(
            &sensor_f32,
            &opt_params,
            &temporal.rs_dx,
            &temporal.rs_dy,
            &mut opt_f32,
        );

        // Stage 4b: Exposure, WB, mains flicker, brightness, contrast, saturation -> RGB24
        temporal.apply_isp_to_rgb24(&opt_f32, sink.width, sink.height, &mut out_rgb);

        // Stage 6: Encode MJPEG (0 B-frames, randomized 15-30 keyframe interval) or raw YUY2
        let is_key = match encoder.encode(&out_rgb, sink.width, sink.height, sink.pixfmt, &mut encoded) {
            Ok(k) => k,
            Err(e) => {
                eprintln!("[vcam:encoder] error: {e}");
                continue;
            }
        };

        // Stage 7: Write to V4L2 sink honoring backpressure
        if let Err(e) = sink.write_frame(&encoded, tick.ts_sec, tick.ts_usec, is_key) {
            eprintln!("[vcam:sink] write error: {e}");
        }

        // Publish atomic RAM preview JPEG (~15 fps) so Studio never locks /dev/videoN
        if pacer.total_ticks % 2 == 0 {
            write_preview_jpeg(
                &rt_dir,
                &out_rgb,
                sink.width,
                sink.height,
                sink.pixfmt,
                &encoded,
                &mut preview_scratch,
            );
        }

        if pacer.total_ticks - last_log_ticks >= 300 {
            last_log_ticks = pacer.total_ticks;
            eprintln!(
                "[vcam:stats] written={} pacer_drops={} bp_drops={} iso={:.0} ae={:?} af={:?} awb={:?} key_int={}",
                sink.frames_written,
                pacer.dropped_frames,
                sink.backpressure_drops,
                sensor.last_iso,
                temporal.ae_phase,
                temporal.af_phase,
                temporal.awb_phase,
                encoder.last_key_interval
            );
        }
    }

    eprintln!("[vcam:daemon] shutting down cleanly...");
    drop(sink);
    teardown_paired_mic(&pw_modules);
    shm.deactivate();
    let _ = fs::remove_file(state_file_path());
    let _ = fs::remove_file(rt_dir.join("preview.jpg"));
    let _ = fs::remove_file(rt_dir.join("preview.jpg.tmp"));
    let _ = fs::remove_dir_all(&sysfs_root);
    let _ = fs::remove_file(&dev.stable_path.strip_prefix(&rt_dir).map(|p| rt_dir.join(p)).unwrap_or_default());
    eprintln!("[vcam:daemon] stopped.");
    Ok(())
}
