//! Minimal embedded HTTP/1.1 server in pure Rust serving:
//! - `/` & `/studio.html` -> interactive media upload & webcam studio UI (`tools/studio.html`)
//! - `/tools/probe.html` & `/probe.html` -> Phase 3 browser verification probe (`tools/probe.html`)
//! - `/api/profile`, `/api/state`, `POST /api/upload`, `POST /api/source`, `DELETE /api/upload`

use crate::daemon::{is_pid_alive, load_runtime_state, preview_jpeg_path, request_source_reload};
use crate::pipeline::source::{is_image_extension, FitMode};
use crate::pipeline::temporal::{compute_ptz_viewport, CID_ZOOM_ABS};
use crate::profile::fourcc_str;
use crate::shm::{ShmHandle, VCAM_SHM_PATH};
use serde::{Deserialize, Serialize};
use std::fs::{self, File};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime};

const MAX_UPLOAD_BYTES: u64 = 512 * 1024 * 1024; // 512 MiB

#[derive(Debug, Clone, Serialize)]
struct MediaItem {
    name: String,
    path: String,
    size_bytes: u64,
    kind: String, // "image" | "video"
    deletable: bool,
}

#[derive(Debug, Deserialize)]
struct SetSourceBody {
    source: String,
    #[serde(default)]
    fit: Option<String>,
}

#[derive(Debug, Deserialize)]
struct PowerBody {
    action: String,
    #[serde(default)]
    profile: Option<String>,
}

#[derive(Debug, Deserialize)]
struct ControlUpdateItem {
    cid: u32,
    value: i32,
}

#[derive(Debug, Deserialize)]
struct ControlBody {
    #[serde(default)]
    cid: Option<u32>,
    #[serde(default)]
    value: Option<i32>,
    #[serde(default)]
    updates: Vec<ControlUpdateItem>,
}

pub struct ProbeHttpServer {
    pub port: u16,
    stop: Arc<AtomicBool>,
    _thread: JoinHandle<()>,
}

impl ProbeHttpServer {
    pub fn start(
        root: &Path,
        fallback_profile_json: String,
        fallback_state_json: String,
        port: u16,
    ) -> Result<Self, String> {
        let listener = TcpListener::bind(("127.0.0.1", port))
            .map_err(|e| format!("bind 127.0.0.1:{port}: {e}"))?;
        let actual_port = listener.local_addr().map_err(|e| e.to_string())?.port();
        listener
            .set_nonblocking(true)
            .map_err(|e| format!("set_nonblocking: {e}"))?;

        let stop = Arc::new(AtomicBool::new(false));
        let stop_t = stop.clone();
        let root_buf: PathBuf = root.to_path_buf();

        let handle = thread::Builder::new()
            .name("vcam-http".into())
            .spawn(move || {
                while !stop_t.load(Ordering::Relaxed) {
                    match listener.accept() {
                        Ok((stream, _)) => {
                            let _ = stream.set_nonblocking(false);
                            let root_c = root_buf.clone();
                            let prof_c = fallback_profile_json.clone();
                            let state_c = fallback_state_json.clone();
                            let stop_c = stop_t.clone();
                            // Handle each HTTP request on a short-lived worker thread so large
                            // video uploads never block live status/preview requests.
                            let _ = thread::spawn(move || {
                                handle_http(stream, &root_c, &prof_c, &state_c, &stop_c);
                            });
                        }
                        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                            thread::sleep(std::time::Duration::from_millis(15));
                        }
                        Err(_) => break,
                    }
                }
            })
            .map_err(|e| format!("spawn http server: {e}"))?;

        Ok(Self {
            port: actual_port,
            stop,
            _thread: handle,
        })
    }
}

impl Drop for ProbeHttpServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
    }
}

fn uploads_dir(root: &Path) -> PathBuf {
    root.join("var").join("uploads")
}

fn classify_media_kind(path: &Path) -> &'static str {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if is_image_extension(&ext) {
        "image"
    } else {
        "video"
    }
}

fn list_media_items(root: &Path) -> Vec<MediaItem> {
    let mut items = Vec::new();
    let dir = uploads_dir(root);
    if let Ok(entries) = fs::read_dir(&dir) {
        let mut list: Vec<_> = entries.flatten().collect();
        list.sort_by_key(|e| {
            e.metadata()
                .and_then(|m| m.modified())
                .ok()
        });
        list.reverse();
        for ent in list {
            let p = ent.path();
            if !p.is_file() {
                continue;
            }
            let Some(name) = p.file_name().and_then(|s| s.to_str()) else {
                continue;
            };
            if name.ends_with(".part") || name.starts_with('.') {
                continue;
            }
            let size = ent.metadata().map(|m| m.len()).unwrap_or(0);
            items.push(MediaItem {
                name: name.to_string(),
                path: p.to_string_lossy().into_owned(),
                size_bytes: size,
                kind: classify_media_kind(&p).to_string(),
                deletable: true,
            });
        }
    }

    // Surface convenient sample media on host if present
    for sample in ["/home/user/cam-test.mp4", "/home/user/cam-test.png"] {
        let p = Path::new(sample);
        if p.is_file() {
            let size = fs::metadata(p).map(|m| m.len()).unwrap_or(0);
            items.push(MediaItem {
                name: p
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or(sample)
                    .to_string(),
                path: sample.to_string(),
                size_bytes: size,
                kind: classify_media_kind(p).to_string(),
                deletable: false,
            });
        }
    }
    items
}

fn sanitize_filename(raw: &str) -> String {
    let base = raw.rsplit(['/', '\\']).next().unwrap_or("upload.bin");
    let mut clean: String = base
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '.' || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    while clean.starts_with('.') {
        clean.remove(0);
    }
    if clean.is_empty() {
        clean = "upload.bin".to_string();
    }
    if clean.len() > 120 {
        clean.truncate(120);
    }
    clean
}

fn percent_decode(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(hex) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                if let Ok(v) = u8::from_str_radix(hex, 16) {
                    out.push(v);
                    i += 3;
                    continue;
                }
            }
        } else if bytes[i] == b'+' {
            out.push(b' ');
            i += 1;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn query_param(query: &str, key: &str) -> Option<String> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == key {
                return Some(percent_decode(v));
            }
        }
    }
    None
}

fn write_response(stream: &mut TcpStream, status: &str, content_type: &str, body: &[u8]) {
    let header = format!(
        "HTTP/1.1 {status}\r\n\
         Content-Type: {content_type}\r\n\
         Content-Length: {}\r\n\
         Cache-Control: no-store\r\n\
         Connection: close\r\n\r\n",
        body.len()
    );
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

fn write_json(stream: &mut TcpStream, status: &str, val: &serde_json::Value) {
    let body = serde_json::to_vec(val).unwrap_or_else(|_| b"{}".to_vec());
    write_response(stream, status, "application/json; charset=utf-8", &body);
}

fn handle_http(
    mut stream: TcpStream,
    root: &Path,
    fallback_profile_json: &str,
    fallback_state_json: &str,
    stop: &AtomicBool,
) {
    let _ = stream.set_read_timeout(Some(std::time::Duration::from_secs(60)));
    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });

    let mut req_line = String::new();
    if reader.read_line(&mut req_line).unwrap_or(0) == 0 {
        return;
    }
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("GET").to_string();
    let path_raw = parts.next().unwrap_or("/").to_string();
    let (path, query) = match path_raw.split_once('?') {
        Some((p, q)) => (p, q),
        None => (path_raw.as_str(), ""),
    };

    // Parse headers
    let mut content_length: u64 = 0;
    loop {
        let mut hline = String::new();
        if reader.read_line(&mut hline).unwrap_or(0) == 0 {
            break;
        }
        let trimmed = hline.trim();
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            if k.eq_ignore_ascii_case("content-length") {
                if let Ok(n) = v.trim().parse::<u64>() {
                    content_length = n;
                }
            }
        }
    }

    match (method.as_str(), path) {
        ("GET", "/") | ("GET", "/studio.html") | ("GET", "/tools/studio.html") => {
            match fs::read(root.join("tools").join("studio.html")) {
                Ok(b) => write_response(&mut stream, "200 OK", "text/html; charset=utf-8", &b),
                Err(_) => write_response(
                    &mut stream,
                    "404 Not Found",
                    "text/plain",
                    b"studio.html not found\n",
                ),
            }
        }
        ("GET", "/probe.html") | ("GET", "/tools/probe.html") => {
            match fs::read(root.join("tools").join("probe.html")) {
                Ok(b) => write_response(&mut stream, "200 OK", "text/html; charset=utf-8", &b),
                Err(_) => write_response(
                    &mut stream,
                    "404 Not Found",
                    "text/plain",
                    b"probe.html not found\n",
                ),
            }
        }
        ("GET", "/api/profile") => {
            let live_prof = load_runtime_state()
                .and_then(|st| fs::read_to_string(&st.profile_path).ok())
                .unwrap_or_else(|| fallback_profile_json.to_string());
            write_response(
                &mut stream,
                "200 OK",
                "application/json; charset=utf-8",
                live_prof.as_bytes(),
            );
        }
        ("GET", "/api/state") => {
            let live_st = load_runtime_state();
            let running = live_st.as_ref().map(|s| is_pid_alive(s.pid)).unwrap_or(false);
            let state_val = match live_st {
                Some(st) if running => serde_json::to_value(&st).unwrap_or(serde_json::Value::Null),
                _ => serde_json::from_str(fallback_state_json).unwrap_or(serde_json::Value::Null),
            };
            // Return state fields at top-level (for probe.html backwards compatibility)
            // plus `running` and `uploads` array for studio.html!
            let uploads = list_media_items(root);
            let mut merged = match state_val {
                serde_json::Value::Object(map) => map,
                _ => serde_json::Map::new(),
            };
            merged.insert("running".to_string(), serde_json::Value::Bool(running));
            if running {
                if let Ok(shm) = ShmHandle::open_existing(VCAM_SHM_PATH) {
                    let (pf, w, h, fps) = shm.active_mode();
                    merged.insert(
                        "mode_fourcc".to_string(),
                        serde_json::Value::String(fourcc_str(pf)),
                    );
                    merged.insert("mode_width".to_string(), serde_json::json!(w));
                    merged.insert("mode_height".to_string(), serde_json::json!(h));
                    merged.insert("mode_fps".to_string(), serde_json::json!(fps));
                    let sw = merged
                        .get("src_width")
                        .and_then(|v| v.as_u64())
                        .unwrap_or(w as u64) as u32;
                    let sh = merged
                        .get("src_height")
                        .and_then(|v| v.as_u64())
                        .unwrap_or(h as u64) as u32;
                    let fit_s = merged
                        .get("fit")
                        .and_then(|v| v.as_str())
                        .unwrap_or("cover");
                    let zoom = (shm.read_ctrl(CID_ZOOM_ABS).unwrap_or(100) as f32 / 100.0)
                        .clamp(1.0, 5.0);
                    let (cx, cy, mx, my) = compute_ptz_viewport(
                        sw.max(1),
                        sh.max(1),
                        w.max(1),
                        h.max(1),
                        FitMode::from_str(fit_s),
                        0.085,
                        zoom,
                    );
                    merged.insert("ptz_crop_x".to_string(), serde_json::json!(cx));
                    merged.insert("ptz_crop_y".to_string(), serde_json::json!(cy));
                    merged.insert("ptz_max_pan".to_string(), serde_json::json!(mx));
                    merged.insert("ptz_max_tilt".to_string(), serde_json::json!(my));
                }
            }
            merged.insert(
                "uploads".to_string(),
                serde_json::to_value(&uploads).unwrap_or(serde_json::Value::Array(vec![])),
            );
            write_json(&mut stream, "200 OK", &serde_json::Value::Object(merged));
        }
        ("GET", "/api/frame.jpg") => {
            match fs::read(preview_jpeg_path()) {
                Ok(bytes) if !bytes.is_empty() => {
                    write_response(&mut stream, "200 OK", "image/jpeg", &bytes);
                }
                _ => write_response(
                    &mut stream,
                    "404 Not Found",
                    "text/plain",
                    b"no preview frame available\n",
                ),
            }
        }
        ("GET", "/api/stream.mjpg") => {
            let _ = stream.set_write_timeout(Some(Duration::from_secs(5)));
            let hdr = "HTTP/1.1 200 OK\r\n\
                       Content-Type: multipart/x-mixed-replace; boundary=vcamframe\r\n\
                       Cache-Control: no-store, no-cache, must-revalidate\r\n\
                       Pragma: no-cache\r\n\
                       Connection: close\r\n\r\n";
            if stream.write_all(hdr.as_bytes()).is_err() || stream.flush().is_err() {
                return;
            }
            let frame_path = preview_jpeg_path();
            let mut last_mtime: Option<SystemTime> = None;
            let mut last_len: u64 = 0;
            let mut missing_since: Option<Instant> = None;
            while !stop.load(Ordering::Relaxed) {
                match fs::metadata(&frame_path) {
                    Ok(meta) => {
                        missing_since = None;
                        let mtime = meta.modified().ok();
                        let flen = meta.len();
                        let changed = mtime != last_mtime || flen != last_len || last_mtime.is_none();
                        if changed && flen > 0 {
                            if let Ok(bytes) = fs::read(&frame_path) {
                                if !bytes.is_empty() {
                                    last_mtime = mtime;
                                    last_len = bytes.len() as u64;
                                    let part_hdr = format!(
                                        "--vcamframe\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\n\r\n",
                                        bytes.len()
                                    );
                                    if stream.write_all(part_hdr.as_bytes()).is_err()
                                        || stream.write_all(&bytes).is_err()
                                        || stream.write_all(b"\r\n").is_err()
                                        || stream.flush().is_err()
                                    {
                                        break;
                                    }
                                }
                            }
                        }
                    }
                    Err(_) => {
                        let since = *missing_since.get_or_insert_with(Instant::now);
                        if since.elapsed() > Duration::from_millis(1500) {
                            break;
                        }
                    }
                }
                thread::sleep(Duration::from_millis(35));
            }
        }
        ("GET", "/api/controls") => match ShmHandle::open_existing(VCAM_SHM_PATH) {
            Ok(shm) => write_json(
                &mut stream,
                "200 OK",
                &serde_json::json!({ "ok": true, "controls": shm.list_controls() }),
            ),
            Err(_) => write_json(
                &mut stream,
                "200 OK",
                &serde_json::json!({ "ok": false, "controls": [] }),
            ),
        },
        ("POST", "/api/control") => {
            if content_length == 0 || content_length > 16384 {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "invalid control body" }),
                );
                return;
            }
            let mut body = vec![0u8; content_length as usize];
            if reader.read_exact(&mut body).is_err() {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "read failed" }),
                );
                return;
            }
            let parsed: ControlBody = match serde_json::from_slice(&body) {
                Ok(v) => v,
                Err(e) => {
                    write_json(
                        &mut stream,
                        "400 Bad Request",
                        &serde_json::json!({ "ok": false, "error": format!("invalid json: {e}") }),
                    );
                    return;
                }
            };
            let shm = match ShmHandle::open_existing(VCAM_SHM_PATH) {
                Ok(s) => s,
                Err(e) => {
                    write_json(
                        &mut stream,
                        "503 Service Unavailable",
                        &serde_json::json!({ "ok": false, "error": e }),
                    );
                    return;
                }
            };
            let mut applied = Vec::new();
            if let (Some(cid), Some(val)) = (parsed.cid, parsed.value) {
                match shm.set_control(cid, val) {
                    Ok(v) => applied.push(serde_json::json!({ "cid": cid, "value": v })),
                    Err(e) => {
                        write_json(
                            &mut stream,
                            "400 Bad Request",
                            &serde_json::json!({ "ok": false, "error": e }),
                        );
                        return;
                    }
                }
            }
            for item in parsed.updates {
                match shm.set_control(item.cid, item.value) {
                    Ok(v) => applied.push(serde_json::json!({ "cid": item.cid, "value": v })),
                    Err(e) => {
                        write_json(
                            &mut stream,
                            "400 Bad Request",
                            &serde_json::json!({ "ok": false, "error": e }),
                        );
                        return;
                    }
                }
            }
            write_json(
                &mut stream,
                "200 OK",
                &serde_json::json!({ "ok": true, "applied": applied }),
            );
        }
        ("POST", "/api/controls/reset") => {
            if content_length > 0 && content_length <= 4096 {
                let mut discard = vec![0u8; content_length as usize];
                let _ = reader.read_exact(&mut discard);
            }
            match ShmHandle::open_existing(VCAM_SHM_PATH) {
                Ok(shm) => {
                    let controls = shm.reset_controls();
                    write_json(
                        &mut stream,
                        "200 OK",
                        &serde_json::json!({ "ok": true, "controls": controls }),
                    );
                }
                Err(e) => write_json(
                    &mut stream,
                    "503 Service Unavailable",
                    &serde_json::json!({ "ok": false, "error": e }),
                ),
            }
        }
        ("POST", "/api/power") => {
            if content_length == 0 || content_length > 4096 {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "invalid body" }),
                );
                return;
            }
            let mut body = vec![0u8; content_length as usize];
            if reader.read_exact(&mut body).is_err() {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "read failed" }),
                );
                return;
            }
            let parsed: PowerBody = match serde_json::from_slice(&body) {
                Ok(v) => v,
                Err(e) => {
                    write_json(
                        &mut stream,
                        "400 Bad Request",
                        &serde_json::json!({ "ok": false, "error": format!("invalid json: {e}") }),
                    );
                    return;
                }
            };
            let exe = std::env::current_exe().unwrap_or_else(|_| root.join("target/release/vcam"));
            match parsed.action.as_str() {
                "down" => {
                    let st = Command::new(&exe)
                        .env("VCAM_ROOT", root)
                        .arg("down")
                        .stdout(Stdio::null())
                        .stderr(Stdio::null())
                        .status();
                    match st {
                        Ok(s) if s.success() => write_json(
                            &mut stream,
                            "200 OK",
                            &serde_json::json!({ "ok": true, "running": false }),
                        ),
                        _ => write_json(
                            &mut stream,
                            "500 Internal Server Error",
                            &serde_json::json!({ "ok": false, "error": "vcam down failed" }),
                        ),
                    }
                }
                "up" => {
                    let prof = parsed.profile.unwrap_or_else(|| "c505e_hd_webcam".to_string());
                    let st = Command::new(&exe)
                        .env("VCAM_ROOT", root)
                        .args(["up", &prof])
                        .stdout(Stdio::null())
                        .stderr(Stdio::null())
                        .status();
                    match st {
                        Ok(s) if s.success() => write_json(
                            &mut stream,
                            "200 OK",
                            &serde_json::json!({ "ok": true, "running": true }),
                        ),
                        _ => write_json(
                            &mut stream,
                            "500 Internal Server Error",
                            &serde_json::json!({ "ok": false, "error": "vcam up failed" }),
                        ),
                    }
                }
                _ => write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "expected action up|down" }),
                ),
            }
        }
        ("POST", "/api/upload") => {
            if content_length == 0 {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "empty upload body" }),
                );
                return;
            }
            if content_length > MAX_UPLOAD_BYTES {
                write_json(
                    &mut stream,
                    "413 Payload Too Large",
                    &serde_json::json!({ "ok": false, "error": "file exceeds 512 MiB limit" }),
                );
                return;
            }
            let raw_name = query_param(query, "name").unwrap_or_else(|| "upload.bin".to_string());
            let fit = query_param(query, "fit").unwrap_or_else(|| "cover".to_string());
            let safe_name = sanitize_filename(&raw_name);
            let dir = uploads_dir(root);
            if let Err(e) = fs::create_dir_all(&dir) {
                write_json(
                    &mut stream,
                    "500 Internal Server Error",
                    &serde_json::json!({ "ok": false, "error": format!("mkdir uploads: {e}") }),
                );
                return;
            }

            let part_path = dir.join(format!("{safe_name}.part"));
            let final_path = dir.join(&safe_name);

            let write_res = (|| -> Result<(), String> {
                let mut f = File::create(&part_path).map_err(|e| format!("create upload: {e}"))?;
                let mut remaining = content_length;
                let mut buf = vec![0u8; 65536];
                while remaining > 0 {
                    let want = (remaining as usize).min(buf.len());
                    reader
                        .read_exact(&mut buf[..want])
                        .map_err(|e| format!("incomplete upload stream: {e}"))?;
                    f.write_all(&buf[..want])
                        .map_err(|e| format!("write upload: {e}"))?;
                    remaining -= want as u64;
                }
                f.flush().map_err(|e| format!("flush upload: {e}"))?;
                fs::rename(&part_path, &final_path).map_err(|e| format!("rename upload: {e}"))?;
                Ok(())
            })();

            if let Err(e) = write_res {
                let _ = fs::remove_file(&part_path);
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": e }),
                );
                return;
            }

            let full_path_str = final_path.to_string_lossy().into_owned();
            match request_source_reload(&full_path_str, &fit) {
                Ok(st) => {
                    write_json(
                        &mut stream,
                        "200 OK",
                        &serde_json::json!({
                            "ok": true,
                            "source": st.source,
                            "fit": st.fit,
                            "kind": classify_media_kind(&final_path),
                            "uploads": list_media_items(root)
                        }),
                    );
                }
                Err(e) => {
                    let _ = fs::remove_file(&final_path);
                    write_json(
                        &mut stream,
                        "400 Bad Request",
                        &serde_json::json!({ "ok": false, "error": e }),
                    );
                }
            }
        }
        ("POST", "/api/source") => {
            if content_length == 0 || content_length > 65536 {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "invalid request body size" }),
                );
                return;
            }
            let mut body = vec![0u8; content_length as usize];
            if reader.read_exact(&mut body).is_err() {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "failed reading request body" }),
                );
                return;
            }
            let parsed: SetSourceBody = match serde_json::from_slice(&body) {
                Ok(v) => v,
                Err(e) => {
                    write_json(
                        &mut stream,
                        "400 Bad Request",
                        &serde_json::json!({ "ok": false, "error": format!("invalid json: {e}") }),
                    );
                    return;
                }
            };
            let current_fit = load_runtime_state()
                .map(|s| s.fit)
                .unwrap_or_else(|| "document".to_string());
            let fit = parsed.fit.unwrap_or(current_fit);
            match request_source_reload(&parsed.source, &fit) {
                Ok(st) => write_json(
                    &mut stream,
                    "200 OK",
                    &serde_json::json!({
                        "ok": true,
                        "source": st.source,
                        "fit": st.fit,
                        "uploads": list_media_items(root)
                    }),
                ),
                Err(e) => write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": e }),
                ),
            }
        }
        ("DELETE", "/api/upload") => {
            let Some(raw_name) = query_param(query, "name") else {
                write_json(
                    &mut stream,
                    "400 Bad Request",
                    &serde_json::json!({ "ok": false, "error": "missing name query param" }),
                );
                return;
            };
            let safe_name = sanitize_filename(&raw_name);
            let target = uploads_dir(root).join(&safe_name);
            let target_str = target.to_string_lossy().into_owned();
            if let Some(st) = load_runtime_state() {
                if st.source == target_str {
                    let _ = request_source_reload("synthetic://office", &st.fit);
                }
            }
            let _ = fs::remove_file(&target);
            let active_src = load_runtime_state()
                .map(|s| s.source)
                .unwrap_or_else(|| "synthetic://office".to_string());
            write_json(
                &mut stream,
                "200 OK",
                &serde_json::json!({
                    "ok": true,
                    "source": active_src,
                    "uploads": list_media_items(root)
                }),
            );
        }
        _ => write_response(&mut stream, "404 Not Found", "text/plain", b"Not Found\n"),
    }
}
