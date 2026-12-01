use crate::profile::DeviceProfile;
use std::fs;
use std::os::unix::fs::symlink;
use std::path::{Path, PathBuf};
use std::process::Command;

#[derive(Debug, Clone)]
pub struct DiscoveredDevice {
    pub dev_path: PathBuf,
    pub stable_path: PathBuf,
    pub video_nr: i32,
    pub dev_major: u32,
    pub dev_minor: u32,
    pub backend: String,
}

extern "C" {
    fn vcam_v4l2_stat_dev(
        path: *const libc::c_char,
        out_major: *mut u32,
        out_minor: *mut u32,
    ) -> libc::c_int;
}

pub fn has_dummy_hcd() -> bool {
    if Path::new("/sys/module/dummy_hcd").is_dir() {
        return true;
    }
    if let Ok(mut entries) = fs::read_dir("/sys/class/udc") {
        if entries.next().is_some() {
            return true;
        }
    }
    Command::new("modinfo")
        .arg("dummy_hcd")
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false)
}

pub fn runtime_dir() -> PathBuf {
    if let Ok(xdg) = std::env::var("XDG_RUNTIME_DIR") {
        if !xdg.is_empty() {
            return PathBuf::from(xdg).join("vcam");
        }
    }
    let uid = unsafe { libc::geteuid() };
    PathBuf::from(format!("/tmp/vcam-{uid}"))
}

pub fn stat_video_device(path: &Path) -> Result<(u32, u32), String> {
    let cpath = std::ffi::CString::new(path.to_string_lossy().as_bytes())
        .map_err(|_| "invalid device path")?;
    let mut maj = 0u32;
    let mut min = 0u32;
    let rc = unsafe { vcam_v4l2_stat_dev(cpath.as_ptr(), &mut maj, &mut min) };
    if rc < 0 {
        return Err(format!("stat {} failed (errno {})", path.display(), -rc));
    }
    Ok((maj, min))
}

fn parse_video_nr(path: &Path) -> Option<i32> {
    let name = path.file_name()?.to_str()?;
    name.strip_prefix("video")?.parse::<i32>().ok()
}

fn is_writable_rw(path: &Path) -> bool {
    fs::OpenOptions::new().read(true).write(true).open(path).is_ok()
}

/// Discovers the best V4L2 device node for this profile without requiring root.
/// Priority:
/// 1. Explicit `--device /dev/videoN` override.
/// 2. Udev stable symlink `/dev/v4l/by-id/vcam-<profile.id>`.
/// 3. Existing v4l2loopback node whose sysfs `name` matches `profile.display_name` and is idle.
/// 4. Any idle (`state == "output"`), writable v4l2loopback node with `exclusive_caps=1`
///    (NEVER touches active capture devices like `/dev/video3`!).
pub fn discover_device(
    profile: &DeviceProfile,
    override_dev: Option<&Path>,
    rt_dir: &Path,
) -> Result<DiscoveredDevice, String> {
    let mut chosen: Option<PathBuf> = None;
    let mut backend = "v4l2loopback".to_string();

    if let Some(ov) = override_dev {
        let canon = fs::canonicalize(ov).unwrap_or_else(|_| ov.to_path_buf());
        if !is_writable_rw(&canon) {
            return Err(format!("override device {} is not writable", canon.display()));
        }
        chosen = Some(canon);
    }

    if chosen.is_none() {
        let udev_link = PathBuf::from(format!("/dev/v4l/by-id/vcam-{}", profile.id));
        if udev_link.exists() {
            if let Ok(canon) = fs::canonicalize(&udev_link) {
                if is_writable_rw(&canon) {
                    chosen = Some(canon);
                }
            }
        }
    }

    // Check if Phase 1b dummy_hcd gadget device exists matching VID:PID
    if chosen.is_none() && has_dummy_hcd() {
        if let Ok(entries) = fs::read_dir("/sys/class/video4linux") {
            for ent in entries.flatten() {
                let p = ent.path();
                let vid = fs::read_to_string(p.join("device/../idVendor"))
                    .unwrap_or_default()
                    .trim()
                    .to_lowercase();
                let pid = fs::read_to_string(p.join("device/../idProduct"))
                    .unwrap_or_default()
                    .trim()
                    .to_lowercase();
                if vid == profile.vid.to_lowercase() && pid == profile.pid.to_lowercase() {
                    let dev = PathBuf::from("/dev").join(ent.file_name());
                    if is_writable_rw(&dev) {
                        chosen = Some(dev);
                        backend = "usb_gadget".to_string();
                        break;
                    }
                }
            }
        }
    }

    // Scan virtual v4l2loopback devices safely (only idle `state == "output"` nodes!).
    if chosen.is_none() {
        let mut exact_match: Option<PathBuf> = None;
        let mut idle_fallback: Option<PathBuf> = None;

        if let Ok(entries) = fs::read_dir("/sys/devices/virtual/video4linux") {
            let mut dirs: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
            dirs.sort();
            for dir in dirs {
                let Some(fname) = dir.file_name().and_then(|s| s.to_str()) else {
                    continue;
                };
                if !fname.starts_with("video") {
                    continue;
                }
                let state = fs::read_to_string(dir.join("state"))
                    .unwrap_or_default()
                    .trim()
                    .to_string();
                let name = fs::read_to_string(dir.join("name"))
                    .unwrap_or_default()
                    .trim()
                    .to_string();
                let dev = PathBuf::from("/dev").join(fname);

                // STRICT SAFETY: Never touch an in-use device (`state != "output"`).
                if state != "output" {
                    continue;
                }
                if !is_writable_rw(&dev) {
                    continue;
                }
                if name == profile.display_name {
                    exact_match = Some(dev);
                    break;
                }
                if idle_fallback.is_none() {
                    idle_fallback = Some(dev);
                }
            }
        }
        chosen = exact_match.or(idle_fallback);
    }

    let dev_path = chosen.ok_or_else(|| {
        format!(
            "no idle writable v4l2loopback device found. Run `sudo ./vcam setup {}` first.",
            profile.id
        )
    })?;

    let video_nr = parse_video_nr(&dev_path)
        .ok_or_else(|| format!("unable to parse video number from {}", dev_path.display()))?;
    let (dev_major, dev_minor) = stat_video_device(&dev_path)?;

    // Ensure stable symlink path exists: prefer system udev path if present, else runtime by-id symlink.
    let udev_stable = PathBuf::from(format!("/dev/v4l/by-id/vcam-{}", profile.id));
    let stable_path = if udev_stable.exists() {
        udev_stable
    } else {
        let rt_by_id = rt_dir.join("by-id");
        fs::create_dir_all(&rt_by_id)
            .map_err(|e| format!("create {}: {e}", rt_by_id.display()))?;
        let link = rt_by_id.join(format!("vcam-{}", profile.id));
        let _ = fs::remove_file(&link);
        symlink(&dev_path, &link).map_err(|e| format!("symlink {}: {e}", link.display()))?;
        link
    };

    Ok(DiscoveredDevice {
        dev_path,
        stable_path,
        video_nr,
        dev_major,
        dev_minor,
        backend,
    })
}

/// Registers a lightweight PipeWire/PulseAudio virtual microphone paired with the
/// profile's display_name & VID/PID so Chromium assigns the same groupId to both
/// videoinput and audioinput. Returns the loaded module IDs for clean teardown.
pub fn setup_paired_mic(profile: &DeviceProfile) -> Vec<u32> {
    let mut loaded = Vec::new();
    let pactl_ok = Command::new("pactl")
        .arg("info")
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false);
    if !pactl_ok {
        return loaded;
    }

    let sink_name = format!("vcam_audio_sink_{}", profile.id);
    let src_name = format!("vcam_audio_mic_{}", profile.id);
    // Label shares prefix with display_name + USB VID/PID properties for Chromium groupId pairing.
    let mic_desc = format!("{} Analog Stereo", profile.display_name);

    let sink_props = format!(
        "sink_properties=\"device.description='{} Monitor' device.vendor.id='0x{}' device.product.id='0x{}'\"",
        profile.display_name, profile.vid, profile.pid
    );
    if let Ok(out) = Command::new("pactl")
        .args([
            "load-module",
            "module-null-sink",
            &format!("sink_name={sink_name}"),
            "rate=48000",
            "channels=2",
            "channel_map=front-left,front-right",
            &sink_props,
        ])
        .output()
    {
        if out.status.success() {
            if let Ok(id) = String::from_utf8_lossy(&out.stdout).trim().parse::<u32>() {
                loaded.push(id);
            }
        }
    }

    if !loaded.is_empty() {
        let src_props = format!(
            "source_properties=\"device.description='{}' device.vendor.id='0x{}' device.product.id='0x{}' device.product.name='{}'\"",
            mic_desc, profile.vid, profile.pid, profile.model
        );
        if let Ok(out) = Command::new("pactl")
            .args([
                "load-module",
                "module-remap-source",
                &format!("source_name={src_name}"),
                &format!("master={sink_name}.monitor"),
                &src_props,
            ])
            .output()
        {
            if out.status.success() {
                if let Ok(id) = String::from_utf8_lossy(&out.stdout).trim().parse::<u32>() {
                    loaded.push(id);
                }
            }
        }
    }

    loaded
}

pub fn teardown_paired_mic(module_ids: &[u32]) {
    for &id in module_ids.iter().rev() {
        let _ = Command::new("pactl")
            .args(["unload-module", &id.to_string()])
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status();
    }
}
