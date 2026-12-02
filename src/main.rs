mod daemon;
mod device;
mod ipc;
mod pipeline;
mod probe_server;
mod profile;
mod psnr;
mod shm;

use daemon::{is_pid_alive, load_runtime_state, request_source_reload, run_daemon, state_file_path};
use device::{has_dummy_hcd, runtime_dir, teardown_paired_mic};
use probe_server::ProbeHttpServer;
use profile::DeviceProfile;
use shm::VCAM_SHM_PATH;
use std::env;
use std::fs;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

fn repo_root() -> PathBuf {
    if let Ok(r) = env::var("VCAM_ROOT") {
        if !r.is_empty() {
            return PathBuf::from(r);
        }
    }
    if let Ok(exe) = env::current_exe() {
        // target/release/vcam -> repo root
        if let Some(p) = exe.parent().and_then(|p| p.parent()).and_then(|p| p.parent()) {
            if p.join("profiles").is_dir() {
                return p.to_path_buf();
            }
        }
    }
    env::current_dir().unwrap_or_else(|_| PathBuf::from("."))
}

fn shim_so_path(root: &Path) -> PathBuf {
    root.join("lib").join("libvcam_v4l2.so")
}

fn usage() {
    eprintln!(
        "vcam — Linux virtual webcam stack\n\
         \n\
         Usage:\n\
         \x20 ./vcam up <profile> [--source <file|v4l2:///dev/videoX>] [--device /dev/videoN] [--no-mic] [--foreground]\n\
         \x20 ./vcam down\n\
         \x20 ./vcam status\n\
         \x20 ./vcam setup <profile> [--backend auto|loopback|gadget] [--video-nr N]\n\
         \x20 ./vcam teardown <profile> [--backend auto|loopback|gadget]\n\
         \x20 ./vcam env\n\
         \x20 ./vcam exec -- <command> [args...]\n\
         \x20 ./vcam set-source <image|video|synthetic://office> [--fit cover|original|contain|document]\n\
         \x20 ./vcam ui [--port N]\n\
         \x20 ./vcam probe [profile] [--serve-only] [--port N]\n\
         \x20 ./vcam capture <device> <out.raw> <frames> <width> <height> [MJPG|YUYV]\n\
         \x20 ./vcam psnr <run1.raw> <run2.raw> <width> <height>"
    );
}

fn cmd_up(root: &Path, args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err("missing <profile>. Usage: ./vcam up <profile> [--source <path>]".into());
    }
    let profile_arg = &args[0];
    let mut source: Option<String> = None;
    let mut device_ov: Option<PathBuf> = None;
    let mut foreground = false;
    let mut no_mic = false;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--source" | "-s" => {
                i += 1;
                source = Some(args.get(i).ok_or("--source requires a value")?.clone());
            }
            "--device" | "-d" => {
                i += 1;
                device_ov = Some(PathBuf::from(args.get(i).ok_or("--device requires a value")?));
            }
            "--foreground" | "-f" => foreground = true,
            "--no-mic" => no_mic = true,
            other => return Err(format!("unknown option '{other}'")),
        }
        i += 1;
    }

    let profile_path = DeviceProfile::resolve_path(root, profile_arg)?;
    // Validate profile early before spawning daemon
    let _ = DeviceProfile::load(&profile_path)?;

    // Stop any previous running daemon cleanly first
    if let Some(st) = load_runtime_state() {
        if is_pid_alive(st.pid) {
            eprintln!("[vcam] stopping previous instance pid={}", st.pid);
            let _ = cmd_down();
        }
    }

    if foreground {
        return run_daemon(
            root,
            &profile_path,
            source.as_deref(),
            device_ov.as_deref(),
            no_mic,
        );
    }

    let rt = runtime_dir();
    fs::create_dir_all(&rt).map_err(|e| e.to_string())?;
    let log_path = rt.join("vcamd.log");
    let log_file = fs::OpenOptions::new()
        .create(true)
        .write(true)
        .truncate(true)
        .open(&log_path)
        .map_err(|e| format!("open {}: {e}", log_path.display()))?;

    let exe = env::current_exe().map_err(|e| e.to_string())?;
    let mut cmd = Command::new(&exe);
    cmd.env("VCAM_ROOT", root)
        .env("VCAM_INTERNAL_RAW", "1")
        .arg("_daemon")
        .arg(&profile_path);
    if let Some(ref s) = source {
        cmd.arg("--source").arg(s);
    }
    if let Some(ref d) = device_ov {
        cmd.arg("--device").arg(d);
    }
    if no_mic {
        cmd.arg("--no-mic");
    }
    cmd.stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::from(log_file));

    // Detach into its own session so the daemon survives parent shell exit
    unsafe {
        cmd.pre_exec(|| {
            libc::setsid();
            Ok(())
        });
    }

    let mut child = cmd.spawn().map_err(|e| format!("spawn vcamd: {e}"))?;
    let child_pid = child.id();

    let deadline = Instant::now() + Duration::from_secs(6);
    while Instant::now() < deadline {
        if let Ok(Some(status)) = child.try_wait() {
            let log = fs::read_to_string(&log_path).unwrap_or_default();
            return Err(format!("vcamd exited early ({status}):\n{log}"));
        }
        if let Some(st) = load_runtime_state() {
            if st.pid == child_pid && Path::new(VCAM_SHM_PATH).exists() {
                eprintln!(
                    "[vcam] UP profile={} device={} stable={} pid={} log={}",
                    st.profile_id,
                    st.dev_path,
                    st.stable_path,
                    st.pid,
                    log_path.display()
                );
                return Ok(());
            }
        }
        thread::sleep(Duration::from_millis(50));
    }

    let log = fs::read_to_string(&log_path).unwrap_or_default();
    let _ = child.kill();
    Err(format!("timed out waiting for vcamd readiness:\n{log}"))
}

fn cmd_down() -> Result<(), String> {
    let Some(st) = load_runtime_state() else {
        let _ = fs::remove_file(VCAM_SHM_PATH);
        eprintln!("[vcam] not running");
        return Ok(());
    };

    if is_pid_alive(st.pid) {
        eprintln!("[vcam] stopping pid={} ({})...", st.pid, st.profile_id);
        unsafe {
            libc::kill(st.pid as libc::pid_t, libc::SIGTERM);
        }
        let deadline = Instant::now() + Duration::from_secs(4);
        while Instant::now() < deadline && is_pid_alive(st.pid) {
            thread::sleep(Duration::from_millis(50));
        }
        if is_pid_alive(st.pid) {
            unsafe {
                libc::kill(st.pid as libc::pid_t, libc::SIGKILL);
            }
            thread::sleep(Duration::from_millis(100));
            teardown_paired_mic(&st.pipewire_modules);
        }
    } else {
        teardown_paired_mic(&st.pipewire_modules);
    }

    let _ = fs::remove_file(state_file_path());
    let _ = fs::remove_file(VCAM_SHM_PATH);
    let _ = fs::remove_file(&st.sock_path);
    let _ = fs::remove_dir_all(&st.sysfs_root);
    eprintln!("[vcam] DOWN ({})", st.profile_id);
    Ok(())
}

fn cmd_status() -> Result<(), String> {
    match load_runtime_state() {
        Some(st) if is_pid_alive(st.pid) => {
            println!("{}", serde_json::to_string_pretty(&st).unwrap());
            Ok(())
        }
        _ => {
            println!("{{\"running\": false}}");
            Err("vcam is not running".into())
        }
    }
}

fn cmd_setup_or_teardown(root: &Path, action: &str, args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err(format!("missing <profile>. Usage: ./vcam {action} <profile> [--backend auto|loopback|gadget]"));
    }
    let profile_path = DeviceProfile::resolve_path(root, &args[0])?;
    let mut backend = "auto".to_string();
    let mut video_nr = "-1".to_string();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--backend" => {
                i += 1;
                backend = args.get(i).ok_or("--backend requires a value")?.clone();
            }
            "--video-nr" => {
                i += 1;
                video_nr = args.get(i).ok_or("--video-nr requires a value")?.clone();
            }
            other => return Err(format!("unknown option '{other}'")),
        }
        i += 1;
    }

    let use_gadget = match backend.as_str() {
        "gadget" => true,
        "loopback" => false,
        "auto" => has_dummy_hcd(),
        other => return Err(format!("unknown backend '{other}'")),
    };

    let script_action = if action == "setup" { "up" } else { "down" };
    let script = if use_gadget {
        eprintln!("[vcam] selected Phase 1b USB ConfigFS gadget backend (dummy_hcd detected)");
        root.join("scripts/setup_usb_gadget.sh")
    } else {
        eprintln!("[vcam] selected Phase 1a v4l2loopback backend (dummy_hcd not exposed)");
        root.join("scripts/setup_v4l2loopback.sh")
    };

    let mut cmd = Command::new("bash");
    cmd.arg(&script).arg(script_action).arg(&profile_path);
    if !use_gadget && script_action == "up" {
        cmd.arg(&video_nr);
    }
    let status = cmd.status().map_err(|e| format!("run {}: {e}", script.display()))?;
    if !status.success() {
        return Err(format!("{} failed with {status}", script.display()));
    }
    Ok(())
}

fn cmd_env(root: &Path) -> Result<(), String> {
    let so = shim_so_path(root);
    println!("export LD_PRELOAD=\"{}\"", so.display());
    if let Some(st) = load_runtime_state() {
        println!("export VCAM_DEVICE=\"{}\"", st.dev_path);
        println!("export VCAM_STABLE_DEVICE=\"{}\"", st.stable_path);
        println!("export VCAM_PROFILE=\"{}\"", st.profile_id);
    }
    Ok(())
}

fn cmd_exec(root: &Path, args: &[String]) -> Result<(), String> {
    let start = if args.first().map(|s| s.as_str()) == Some("--") {
        1
    } else {
        0
    };
    if start >= args.len() {
        return Err("Usage: ./vcam exec -- <command> [args...]".into());
    }
    let so = shim_so_path(root);
    let existing = env::var("LD_PRELOAD").unwrap_or_default();
    let preload = if existing.is_empty() {
        so.to_string_lossy().into_owned()
    } else {
        format!("{}:{existing}", so.display())
    };
    let err = Command::new(&args[start])
        .args(&args[start + 1..])
        .env("LD_PRELOAD", preload)
        .env_remove("VCAM_INTERNAL_RAW")
        .exec();
    Err(format!("exec {} failed: {err}", args[start]))
}

fn cmd_probe(root: &Path, args: &[String]) -> Result<(), String> {
    let mut serve_only = false;
    let mut port: u16 = 0;
    let mut mode = "full".to_string();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--serve-only" => serve_only = true,
            "--port" => {
                i += 1;
                port = args
                    .get(i)
                    .ok_or("--port requires a number")?
                    .parse::<u16>()
                    .map_err(|_| "invalid port")?;
            }
            "--mode" => {
                i += 1;
                mode = args.get(i).ok_or("--mode requires a value")?.clone();
            }
            _ => {}
        }
        i += 1;
    }

    let st = load_runtime_state().ok_or("vcam is not running; run `./vcam up <profile>` first")?;
    if !is_pid_alive(st.pid) {
        return Err("vcam daemon is not alive; run `./vcam up <profile>` first".into());
    }
    let profile_json = fs::read_to_string(&st.profile_path)
        .map_err(|e| format!("read {}: {e}", st.profile_path))?;
    let state_json = serde_json::to_string(&st).map_err(|e| e.to_string())?;

    let srv = ProbeHttpServer::start(root, profile_json, state_json, port)?;
    let url = format!(
        "http://127.0.0.1:{}/tools/probe.html?autorun=1&mode={}",
        srv.port, mode
    );
    eprintln!("[vcam:probe] serving probe at {url}");

    if serve_only {
        eprintln!("[vcam:probe] press Ctrl+C to stop server");
        loop {
            thread::sleep(Duration::from_secs(1));
        }
    }

    let chrome_bin = ["/usr/bin/google-chrome", "/usr/bin/chromium", "/usr/bin/chromium-browser"]
        .iter()
        .find(|p| Path::new(p).exists())
        .ok_or("no Chrome/Chromium binary found for headless probe")?;

    let tmp_profile = std::env::temp_dir().join(format!("vcam-chrome-probe-{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp_profile);
    let so = shim_so_path(root);

    let mut child = Command::new(chrome_bin)
        .env("LD_PRELOAD", &so)
        .env_remove("VCAM_INTERNAL_RAW")
        .args([
            "--headless=new",
            "--no-sandbox",
            "--disable-gpu",
            "--use-fake-ui-for-media-stream",
            "--autoplay-policy=no-user-gesture-required",
            "--enable-logging=stderr",
            "--v=0",
            &format!("--user-data-dir={}", tmp_profile.display()),
            &url,
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("spawn {chrome_bin}: {e}"))?;

    let stderr = child.stderr.take().ok_or("missing chrome stderr")?;
    let (tx, rx) = std::sync::mpsc::channel::<String>();
    let reader_handle = thread::spawn(move || {
        use std::io::{BufRead, BufReader};
        let mut br = BufReader::new(stderr);
        let mut line = String::new();
        let mut chunks = String::new();
        let mut collecting = false;
        while br.read_line(&mut line).unwrap_or(0) > 0 {
            if let Some(idx) = line.find("VCAM_PROBE_CHUNK:") {
                let rest = &line[idx + "VCAM_PROBE_CHUNK:".len()..];
                let trimmed = rest.split("\", source:").next().unwrap_or(rest).trim();
                chunks.push_str(trimmed);
                collecting = true;
            } else if line.contains("VCAM_PROBE_END") && collecting {
                let _ = tx.send(chunks);
                break;
            } else if let Some(idx) = line.find("VCAM_PROBE_JSON:") {
                let rest = &line[idx + "VCAM_PROBE_JSON:".len()..];
                let trimmed = rest.split("\", source:").next().unwrap_or(rest).trim();
                let _ = tx.send(trimmed.to_string());
                break;
            }
            line.clear();
        }
    });

    let timeout = Duration::from_secs(90);
    let report = rx.recv_timeout(timeout);
    let _ = child.kill();
    let _ = child.wait();
    let _ = reader_handle.join();
    let _ = fs::remove_dir_all(&tmp_profile);

    match report {
        Ok(json_str) => {
            // Unescape Chrome's stderr console string formatting if needed
            let unescaped = if json_str.contains("\\\"") {
                json_str.replace("\\\"", "\"")
            } else {
                json_str
            };
            // Pretty-print if valid JSON
            match serde_json::from_str::<serde_json::Value>(&unescaped) {
                Ok(v) => {
                    println!("{}", serde_json::to_string_pretty(&v).unwrap());
                    Ok(())
                }
                Err(_) => {
                    println!("{unescaped}");
                    Ok(())
                }
            }
        }
        Err(_) => Err("timed out waiting for VCAM_PROBE_JSON from Chrome".into()),
    }
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        usage();
        std::process::exit(2);
    }
    let root = repo_root();
    let res = match args[1].as_str() {
        "up" => cmd_up(&root, &args[2..]),
        "down" => cmd_down(),
        "status" => cmd_status(),
        "setup" => cmd_setup_or_teardown(&root, "setup", &args[2..]),
        "teardown" => cmd_setup_or_teardown(&root, "teardown", &args[2..]),
        "env" => cmd_env(&root),
        "exec" => cmd_exec(&root, &args[2..]),
        "set-source" => {
            if args.len() < 3 {
                Err("Usage: ./vcam set-source <path|synthetic://office> [--fit cover|contain]".into())
            } else {
                let src = &args[2];
                let mut fit = "document".to_string();
                let mut i = 3;
                while i < args.len() {
                    if args[i] == "--fit" {
                        i += 1;
                        if let Some(f) = args.get(i) {
                            fit = f.clone();
                        }
                    }
                    i += 1;
                }
                request_source_reload(src, &fit).map(|st| {
                    eprintln!("[vcam] active source -> '{}' (fit={})", st.source, st.fit);
                })
            }
        }
        "ui" => {
            let mut forwarded = vec!["--serve-only".to_string()];
            forwarded.extend_from_slice(&args[2..]);
            cmd_probe(&root, &forwarded)
        }
        "probe" => cmd_probe(&root, &args[2..]),
        "capture" => {
            if args.len() < 7 {
                Err("Usage: ./vcam capture <dev> <out.raw> <frames> <w> <h> [MJPG|YUYV]".into())
            } else {
                let dev = PathBuf::from(&args[2]);
                let out = PathBuf::from(&args[3]);
                let frames: usize = args[4].parse().unwrap_or(30);
                let w: u32 = args[5].parse().unwrap_or(640);
                let h: u32 = args[6].parse().unwrap_or(480);
                let fmt = args.get(7).map(|s| s.as_str()).unwrap_or("MJPG");
                psnr::capture_raw_frames(&dev, &out, frames, w, h, fmt)
            }
        }
        "psnr" => {
            if args.len() < 6 {
                Err("Usage: ./vcam psnr <run1.raw> <run2.raw> <w> <h>".into())
            } else {
                let r1 = PathBuf::from(&args[2]);
                let r2 = PathBuf::from(&args[3]);
                let w: u32 = args[4].parse().unwrap_or(640);
                let h: u32 = args[5].parse().unwrap_or(480);
                match psnr::compare_runs_psnr(&r1, &r2, w, h) {
                    Ok(true) => Ok(()),
                    Ok(false) => Err("identical frames detected (PSNR == inf)".into()),
                    Err(e) => Err(e),
                }
            }
        }
        "_daemon" => {
            if args.len() < 3 {
                Err("_daemon requires profile path".into())
            } else {
                let profile_path = PathBuf::from(&args[2]);
                let mut source: Option<String> = None;
                let mut device_ov: Option<PathBuf> = None;
                let mut no_mic = false;
                let mut i = 3;
                while i < args.len() {
                    match args[i].as_str() {
                        "--source" => {
                            i += 1;
                            source = args.get(i).cloned();
                        }
                        "--device" => {
                            i += 1;
                            device_ov = args.get(i).map(PathBuf::from);
                        }
                        "--no-mic" => no_mic = true,
                        _ => {}
                    }
                    i += 1;
                }
                run_daemon(
                    &root,
                    &profile_path,
                    source.as_deref(),
                    device_ov.as_deref(),
                    no_mic,
                )
            }
        }
        "-h" | "--help" | "help" => {
            usage();
            Ok(())
        }
        other => Err(format!("unknown subcommand '{other}'")),
    };

    if let Err(e) = res {
        eprintln!("[vcam] ERROR: {e}");
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use crate::shm::VcamShm;

    extern "C" {
        fn vcam_shm_c_sizeof() -> u64;
    }

    #[test]
    fn c_and_rust_shm_struct_sizes_match_exactly() {
        let c_sz = unsafe { vcam_shm_c_sizeof() } as usize;
        let rust_sz = std::mem::size_of::<VcamShm>();
        assert_eq!(c_sz, rust_sz, "C struct vcam_shm ({c_sz}) != Rust VcamShm ({rust_sz})");
    }
}
