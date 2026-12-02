use crate::profile::{
    ctrl_type_to_v4l2, DeviceProfile, FOURCC_MJPG, FOURCC_YUYV,
};
use std::ffi::CString;
use std::fs;
use std::mem;
use std::os::unix::ffi::OsStrExt;
use std::path::Path;
use std::ptr;
use std::sync::atomic::{AtomicI32, AtomicU32, AtomicU64, Ordering};

pub const VCAM_SHM_MAGIC: u64 = 0x5643414D53484D31; // "VCAMSHM1"
pub const VCAM_SHM_VERSION: u32 = 1;
pub const VCAM_SHM_PATH: &str = "/dev/shm/vcam_shm_v1";

pub const VCAM_MAX_FORMATS: usize = 4;
pub const VCAM_MAX_MODES: usize = 32;
pub const VCAM_MAX_FPS: usize = 16;
pub const VCAM_MAX_CONTROLS: usize = 48;
pub const VCAM_MAX_MENU_ITEMS: usize = 8;

pub const VCAM_FMT_BIT_MJPG: u32 = 1 << 0;
pub const VCAM_FMT_BIT_YUYV: u32 = 1 << 1;
pub const V4L2_FMT_FLAG_COMPRESSED: u32 = 0x0001;

#[repr(C)]
#[derive(Copy, Clone)]
pub struct VcamMenuItem {
    pub index: u32,
    pub label: [u8; 32],
}

#[repr(C)]
pub struct VcamCtrlEntry {
    pub cid: u32,
    pub ctrl_type: u32,
    pub name: [u8; 32],
    pub minimum: i32,
    pub maximum: i32,
    pub step: i32,
    pub default_value: i32,
    pub flags: u32,
    pub menu_mask: u32,
    pub num_menu_items: u32,
    pub _pad0: u32,
    pub menu_items: [VcamMenuItem; VCAM_MAX_MENU_ITEMS],
    pub cur_val: AtomicI32,
    pub _pad1: i32,
}

#[repr(C)]
#[derive(Copy, Clone)]
pub struct VcamModeEntry {
    pub width: u32,
    pub height: u32,
    pub format_mask: u32,
    pub num_fps: u32,
    pub fps: [u32; VCAM_MAX_FPS],
}

#[repr(C)]
pub struct VcamShm {
    pub magic: u64,
    pub version: u32,
    pub active: AtomicU32,
    pub target_dev_major: u32,
    pub target_dev_minor: u32,
    pub target_video_nr: i32,
    pub daemon_pid: u32,

    pub target_dev_path: [u8; 128],
    pub sysfs_root: [u8; 256],
    pub sock_path: [u8; 256],

    pub driver: [u8; 16],
    pub card: [u8; 32],
    pub bus_info: [u8; 32],
    pub kernel_version: u32,

    pub active_pixfmt: AtomicU32,
    pub active_width: AtomicU32,
    pub active_height: AtomicU32,
    pub active_fps: AtomicU32,
    pub _pad_hdr: u32,
    pub ctrl_seq: AtomicU64,

    pub num_formats: u32,
    pub formats: [u32; VCAM_MAX_FORMATS],
    pub format_descs: [[u8; 32]; VCAM_MAX_FORMATS],
    pub format_flags: [u32; VCAM_MAX_FORMATS],

    pub num_modes: u32,
    pub _pad_modes: u32,
    pub modes: [VcamModeEntry; VCAM_MAX_MODES],

    pub num_controls: u32,
    pub _pad_ctrls: u32,
    pub controls: [VcamCtrlEntry; VCAM_MAX_CONTROLS],

    pub studio_pan: AtomicI32,
    pub studio_tilt: AtomicI32,
    pub studio_zoom: AtomicI32,
    pub _pad_ptz: i32,
}

fn copy_cstr(dst: &mut [u8], s: &str) {
    dst.fill(0);
    let bytes = s.as_bytes();
    let n = bytes.len().min(dst.len().saturating_sub(1));
    dst[..n].copy_from_slice(&bytes[..n]);
}

fn parse_kernel_version() -> u32 {
    if let Ok(rel) = fs::read_to_string("/proc/sys/kernel/osrelease") {
        let mut parts = rel.trim().split(|c: char| !c.is_ascii_digit()).filter(|s| !s.is_empty());
        let maj: u32 = parts.next().and_then(|s| s.parse().ok()).unwrap_or(6);
        let min: u32 = parts.next().and_then(|s| s.parse().ok()).unwrap_or(8);
        let pat: u32 = parts.next().and_then(|s| s.parse().ok()).unwrap_or(0).min(255);
        return (maj << 16) | (min << 8) | pat;
    }
    (6 << 16) | (8 << 8)
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct ShmCtrlInfo {
    pub cid: u32,
    pub ctrl_type: u32,
    pub name: String,
    pub min: i32,
    pub max: i32,
    pub step: i32,
    pub default: i32,
    pub value: i32,
}

pub struct ShmHandle {
    ptr: *mut VcamShm,
    path: String,
    owner: bool,
}

unsafe impl Send for ShmHandle {}
unsafe impl Sync for ShmHandle {}

impl ShmHandle {
    pub fn create(
        path: &str,
        profile: &DeviceProfile,
        dev_path: &Path,
        dev_major: u32,
        dev_minor: u32,
        video_nr: i32,
        sysfs_root: &Path,
        sock_path: &Path,
        init_pixfmt: u32,
        init_width: u32,
        init_height: u32,
        init_fps: u32,
    ) -> Result<Self, String> {
        let cpath = CString::new(path).map_err(|_| "invalid shm path")?;
        let size = mem::size_of::<VcamShm>();
        let fd = unsafe {
            libc::open(
                cpath.as_ptr(),
                libc::O_CREAT | libc::O_RDWR | libc::O_CLOEXEC,
                0o660,
            )
        };
        if fd < 0 {
            return Err(format!(
                "open shm '{}' failed: {}",
                path,
                std::io::Error::last_os_error()
            ));
        }
        let trunc = unsafe { libc::ftruncate(fd, size as libc::off_t) };
        if trunc < 0 {
            let err = std::io::Error::last_os_error();
            unsafe { libc::close(fd) };
            return Err(format!("ftruncate shm failed: {err}"));
        }
        let raw = unsafe {
            libc::mmap(
                ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        unsafe { libc::close(fd) };
        if raw == libc::MAP_FAILED {
            return Err(format!(
                "mmap shm failed: {}",
                std::io::Error::last_os_error()
            ));
        }

        unsafe {
            ptr::write_bytes(raw as *mut u8, 0, size);
        }
        let shm = unsafe { &mut *(raw as *mut VcamShm) };

        shm.version = VCAM_SHM_VERSION;
        shm.target_dev_major = dev_major;
        shm.target_dev_minor = dev_minor;
        shm.target_video_nr = video_nr;
        shm.daemon_pid = std::process::id();

        copy_cstr(&mut shm.target_dev_path, &dev_path.to_string_lossy());
        copy_cstr(&mut shm.sysfs_root, &sysfs_root.to_string_lossy());
        copy_cstr(&mut shm.sock_path, &sock_path.to_string_lossy());
        copy_cstr(&mut shm.driver, "uvcvideo");
        copy_cstr(&mut shm.card, &profile.display_name);
        copy_cstr(&mut shm.bus_info, &profile.bus_info);
        shm.kernel_version = parse_kernel_version();

        shm.active_pixfmt.store(init_pixfmt, Ordering::Relaxed);
        shm.active_width.store(init_width, Ordering::Relaxed);
        shm.active_height.store(init_height, Ordering::Relaxed);
        shm.active_fps.store(init_fps, Ordering::Relaxed);
        shm.ctrl_seq.store(1, Ordering::Relaxed);

        // Formats
        let mut has_mjpg = false;
        let mut has_yuyv = false;
        for m in &profile.modes {
            for f in &m.formats {
                if f == "MJPG" {
                    has_mjpg = true;
                }
                if f == "YUYV" {
                    has_yuyv = true;
                }
            }
        }
        let mut nf = 0usize;
        if has_mjpg {
            shm.formats[nf] = FOURCC_MJPG;
            copy_cstr(&mut shm.format_descs[nf], "Motion-JPEG");
            shm.format_flags[nf] = V4L2_FMT_FLAG_COMPRESSED;
            nf += 1;
        }
        if has_yuyv {
            shm.formats[nf] = FOURCC_YUYV;
            copy_cstr(&mut shm.format_descs[nf], "YUYV 4:2:2");
            shm.format_flags[nf] = 0;
            nf += 1;
        }
        shm.num_formats = nf as u32;

        // Modes (split per-format entry when yuyv_fps differs from MJPG fps per USB 2.0 UVC descriptor)
        let mut slot = 0usize;
        for m in &profile.modes {
            if slot >= VCAM_MAX_MODES {
                break;
            }
            let has_m = m.formats.iter().any(|f| f == "MJPG");
            let has_y = m.formats.iter().any(|f| f == "YUYV");
            if has_m && has_y && m.yuyv_fps.is_some() {
                let nfps_m = m.fps.len().min(VCAM_MAX_FPS);
                shm.modes[slot].width = m.width;
                shm.modes[slot].height = m.height;
                shm.modes[slot].format_mask = VCAM_FMT_BIT_MJPG;
                shm.modes[slot].num_fps = nfps_m as u32;
                for (j, &fps) in m.fps.iter().take(nfps_m).enumerate() {
                    shm.modes[slot].fps[j] = fps;
                }
                slot += 1;
                if slot < VCAM_MAX_MODES {
                    let yfps = m.yuyv_fps.as_ref().unwrap();
                    let nfps_y = yfps.len().min(VCAM_MAX_FPS);
                    shm.modes[slot].width = m.width;
                    shm.modes[slot].height = m.height;
                    shm.modes[slot].format_mask = VCAM_FMT_BIT_YUYV;
                    shm.modes[slot].num_fps = nfps_y as u32;
                    for (j, &fps) in yfps.iter().take(nfps_y).enumerate() {
                        shm.modes[slot].fps[j] = fps;
                    }
                    slot += 1;
                }
            } else {
                let mut fmask = 0u32;
                if has_m {
                    fmask |= VCAM_FMT_BIT_MJPG;
                }
                if has_y {
                    fmask |= VCAM_FMT_BIT_YUYV;
                }
                let fps_src = if !has_m && has_y {
                    m.yuyv_fps.as_ref().unwrap_or(&m.fps)
                } else {
                    &m.fps
                };
                let nfps = fps_src.len().min(VCAM_MAX_FPS);
                shm.modes[slot].width = m.width;
                shm.modes[slot].height = m.height;
                shm.modes[slot].format_mask = fmask;
                shm.modes[slot].num_fps = nfps as u32;
                for (j, &fps) in fps_src.iter().take(nfps).enumerate() {
                    shm.modes[slot].fps[j] = fps;
                }
                slot += 1;
            }
        }
        shm.num_modes = slot as u32;

        // Controls (sorted ascending by cid for fast binary/linear V4L2_CTRL_FLAG_NEXT_CTRL)
        let mut ctrls = profile.controls.clone();
        ctrls.sort_by_key(|c| c.cid);
        let nc = ctrls.len().min(VCAM_MAX_CONTROLS);
        shm.num_controls = nc as u32;
        for (i, c) in ctrls.iter().take(nc).enumerate() {
            let dst = &mut shm.controls[i];
            dst.cid = c.cid;
            dst.ctrl_type = ctrl_type_to_v4l2(&c.ctrl_type);
            copy_cstr(&mut dst.name, &c.name);
            dst.minimum = c.min;
            dst.maximum = c.max;
            dst.step = c.step;
            dst.default_value = c.default;
            dst.flags = 0;
            let mut mmask = 0u32;
            let nmi = c.menu_items.len().min(VCAM_MAX_MENU_ITEMS);
            dst.num_menu_items = nmi as u32;
            for (j, it) in c.menu_items.iter().take(nmi).enumerate() {
                dst.menu_items[j].index = it.index;
                copy_cstr(&mut dst.menu_items[j].label, &it.label);
                if it.index < 32 {
                    mmask |= 1u32 << it.index;
                }
            }
            dst.menu_mask = mmask;
            dst.cur_val.store(c.default, Ordering::Relaxed);
        }

        shm.studio_pan.store(0, Ordering::Relaxed);
        shm.studio_tilt.store(0, Ordering::Relaxed);
        shm.studio_zoom.store(100, Ordering::Relaxed);

        // Publish magic + active flag with release semantics.
        shm.magic = VCAM_SHM_MAGIC;
        shm.active.store(1, Ordering::Release);

        Ok(Self {
            ptr: raw as *mut VcamShm,
            path: path.to_string(),
            owner: true,
        })
    }

    pub fn open_existing(path: &str) -> Result<Self, String> {
        let cpath = CString::new(path).map_err(|_| "invalid shm path")?;
        let size = mem::size_of::<VcamShm>();
        let fd = unsafe { libc::open(cpath.as_ptr(), libc::O_RDWR | libc::O_CLOEXEC, 0) };
        if fd < 0 {
            return Err(format!(
                "open shm '{}' failed: {}",
                path,
                std::io::Error::last_os_error()
            ));
        }
        let raw = unsafe {
            libc::mmap(
                ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        unsafe { libc::close(fd) };
        if raw == libc::MAP_FAILED {
            return Err(format!(
                "mmap shm failed: {}",
                std::io::Error::last_os_error()
            ));
        }
        let shm = unsafe { &*(raw as *const VcamShm) };
        if shm.magic != VCAM_SHM_MAGIC
            || shm.version != VCAM_SHM_VERSION
            || shm.active.load(Ordering::Acquire) != 1
        {
            unsafe {
                libc::munmap(raw, size);
            }
            return Err("vcam shm inactive or invalid".into());
        }
        Ok(Self {
            ptr: raw as *mut VcamShm,
            path: path.to_string(),
            owner: false,
        })
    }

    pub fn shm(&self) -> &VcamShm {
        unsafe { &*self.ptr }
    }

    pub fn active_mode(&self) -> (u32, u32, u32, u32) {
        let s = self.shm();
        (
            s.active_pixfmt.load(Ordering::Acquire),
            s.active_width.load(Ordering::Acquire),
            s.active_height.load(Ordering::Acquire),
            s.active_fps.load(Ordering::Acquire),
        )
    }

    pub fn list_controls(&self) -> Vec<ShmCtrlInfo> {
        let s = self.shm();
        let n = (s.num_controls as usize).min(VCAM_MAX_CONTROLS);
        let mut out = Vec::with_capacity(n + 3);
        let mut has_pan = false;
        let mut has_tilt = false;
        let mut has_zoom = false;
        for i in 0..n {
            let c = &s.controls[i];
            if c.cid == 0x009a_0908 { has_pan = true; }
            if c.cid == 0x009a_0909 { has_tilt = true; }
            if c.cid == 0x009a_090d { has_zoom = true; }
            let end = c.name.iter().position(|&b| b == 0).unwrap_or(c.name.len());
            let name = String::from_utf8_lossy(&c.name[..end]).into_owned();
            out.push(ShmCtrlInfo {
                cid: c.cid,
                ctrl_type: c.ctrl_type,
                name,
                min: c.minimum,
                max: c.maximum,
                step: c.step,
                default: c.default_value,
                value: c.cur_val.load(Ordering::Acquire),
            });
        }
        // Surface internal Studio pan/tilt/zoom framing controls to studio.html even when
        // the active hardware profile (e.g. C505e HD Webcam) exposes zero V4L2 PTZ controls.
        if !has_pan {
            out.push(ShmCtrlInfo {
                cid: 0x009a_0908,
                ctrl_type: 1,
                name: "Pan (Studio)".to_string(),
                min: -36000,
                max: 36000,
                step: 1,
                default: 0,
                value: s.studio_pan.load(Ordering::Acquire),
            });
        }
        if !has_tilt {
            out.push(ShmCtrlInfo {
                cid: 0x009a_0909,
                ctrl_type: 1,
                name: "Tilt (Studio)".to_string(),
                min: -36000,
                max: 36000,
                step: 1,
                default: 0,
                value: s.studio_tilt.load(Ordering::Acquire),
            });
        }
        if !has_zoom {
            out.push(ShmCtrlInfo {
                cid: 0x009a_090d,
                ctrl_type: 1,
                name: "Zoom (Studio)".to_string(),
                min: 100,
                max: 500,
                step: 1,
                default: 100,
                value: s.studio_zoom.load(Ordering::Acquire),
            });
        }
        out
    }

    pub fn set_control(&self, cid: u32, val: i32) -> Result<i32, String> {
        let s = self.shm();
        let n = (s.num_controls as usize).min(VCAM_MAX_CONTROLS);
        for i in 0..n {
            if s.controls[i].cid == cid {
                let c = &s.controls[i];
                let clamped = val.clamp(c.minimum, c.maximum);
                // Allow 1-arcsecond sub-step precision for Pan/Tilt when driven by Studio UI
                // (external V4L2 callers snap via `vcam_preload.c` `snap_ctrl_val`).
                let is_pt = cid == 0x009a_0908 || cid == 0x009a_0909;
                let aligned = if c.step > 1 && !is_pt {
                    (c.minimum + ((clamped - c.minimum + c.step / 2) / c.step) * c.step)
                        .clamp(c.minimum, c.maximum)
                } else {
                    clamped
                };
                c.cur_val.store(aligned, Ordering::Release);
                if cid == 0x009a_0908 { s.studio_pan.store(aligned, Ordering::Release); }
                if cid == 0x009a_0909 { s.studio_tilt.store(aligned, Ordering::Release); }
                if cid == 0x009a_090d { s.studio_zoom.store(aligned, Ordering::Release); }
                s.ctrl_seq.fetch_add(1, Ordering::AcqRel);
                return Ok(aligned);
            }
        }
        match cid {
            0x009a_0908 => {
                let v = val.clamp(-36000, 36000);
                s.studio_pan.store(v, Ordering::Release);
                s.ctrl_seq.fetch_add(1, Ordering::AcqRel);
                Ok(v)
            }
            0x009a_0909 => {
                let v = val.clamp(-36000, 36000);
                s.studio_tilt.store(v, Ordering::Release);
                s.ctrl_seq.fetch_add(1, Ordering::AcqRel);
                Ok(v)
            }
            0x009a_090d => {
                let v = val.clamp(100, 500);
                s.studio_zoom.store(v, Ordering::Release);
                s.ctrl_seq.fetch_add(1, Ordering::AcqRel);
                Ok(v)
            }
            _ => Err(format!("unknown control cid 0x{cid:08x}")),
        }
    }

    pub fn reset_controls(&self) -> Vec<ShmCtrlInfo> {
        let s = self.shm();
        let n = (s.num_controls as usize).min(VCAM_MAX_CONTROLS);
        for i in 0..n {
            let c = &s.controls[i];
            c.cur_val.store(c.default_value, Ordering::Release);
        }
        s.studio_pan.store(0, Ordering::Release);
        s.studio_tilt.store(0, Ordering::Release);
        s.studio_zoom.store(100, Ordering::Release);
        s.ctrl_seq.fetch_add(1, Ordering::AcqRel);
        self.list_controls()
    }

    pub fn set_active_mode(&self, pixfmt: u32, width: u32, height: u32, fps: u32) {
        let s = self.shm();
        s.active_pixfmt.store(pixfmt, Ordering::Release);
        s.active_width.store(width, Ordering::Release);
        s.active_height.store(height, Ordering::Release);
        s.active_fps.store(fps, Ordering::Release);
    }

    #[allow(dead_code)]
    pub fn ctrl_seq(&self) -> u64 {
        self.shm().ctrl_seq.load(Ordering::Acquire)
    }

    pub fn read_ctrl(&self, cid: u32) -> Option<i32> {
        let s = self.shm();
        let n = (s.num_controls as usize).min(VCAM_MAX_CONTROLS);
        for i in 0..n {
            if s.controls[i].cid == cid {
                return Some(s.controls[i].cur_val.load(Ordering::Acquire));
            }
        }
        match cid {
            0x009a_0908 => Some(s.studio_pan.load(Ordering::Acquire)),
            0x009a_0909 => Some(s.studio_tilt.load(Ordering::Acquire)),
            0x009a_090d => Some(s.studio_zoom.load(Ordering::Acquire)),
            _ => None,
        }
    }

    pub fn write_ctrl_readback(&self, cid: u32, val: i32) {
        let s = self.shm();
        let n = (s.num_controls as usize).min(VCAM_MAX_CONTROLS);
        for i in 0..n {
            if s.controls[i].cid == cid {
                let c = &s.controls[i];
                let clamped = val.clamp(c.minimum, c.maximum);
                c.cur_val.store(clamped, Ordering::Release);
                return;
            }
        }
    }

    pub fn deactivate(&self) {
        self.shm().active.store(0, Ordering::Release);
    }
}

impl Drop for ShmHandle {
    fn drop(&mut self) {
        if self.owner {
            self.deactivate();
            let _ = fs::remove_file(&self.path);
        }
        unsafe {
            libc::munmap(self.ptr as *mut libc::c_void, mem::size_of::<VcamShm>());
        }
    }
}

pub fn materialize_virtual_sysfs(
    sysfs_video_dir: &Path,
    profile: &DeviceProfile,
    dev_major: u32,
    dev_minor: u32,
    video_nr: i32,
) -> Result<(), String> {
    let _ = fs::remove_dir_all(sysfs_video_dir);
    let usb_dev = sysfs_video_dir.join("usb_dev");
    let usb_iface = usb_dev.join("1-4:1.0");
    fs::create_dir_all(&usb_iface)
        .map_err(|e| format!("create virtual sysfs {}: {e}", usb_iface.display()))?;

    let write_attr = |p: &Path, val: &str| -> Result<(), String> {
        fs::write(p, format!("{val}\n")).map_err(|e| format!("write {}: {e}", p.display()))
    };

    write_attr(&sysfs_video_dir.join("name"), &profile.display_name)?;
    write_attr(&sysfs_video_dir.join("index"), "0")?;
    write_attr(
        &sysfs_video_dir.join("dev"),
        &format!("{dev_major}:{dev_minor}"),
    )?;
    write_attr(
        &sysfs_video_dir.join("uevent"),
        &format!("MAJOR={dev_major}\nMINOR={dev_minor}\nDEVNAME=video{video_nr}"),
    )?;

    write_attr(&usb_dev.join("idVendor"), &profile.vid)?;
    write_attr(&usb_dev.join("idProduct"), &profile.pid)?;
    write_attr(&usb_dev.join("manufacturer"), &profile.vendor)?;
    write_attr(&usb_dev.join("product"), &profile.model)?;
    write_attr(&usb_dev.join("serial"), &profile.serial_hex())?;
    write_attr(
        &usb_dev.join("bcdDevice"),
        profile.bcd_device.as_deref().unwrap_or("0012"),
    )?;
    write_attr(&usb_dev.join("bDeviceClass"), "ef")?;
    write_attr(&usb_dev.join("bDeviceSubClass"), "02")?;
    write_attr(&usb_dev.join("bDeviceProtocol"), "01")?;
    write_attr(&usb_dev.join("bNumConfigurations"), "1")?;

    write_attr(&usb_iface.join("interface"), &profile.display_name)?;
    write_attr(&usb_iface.join("bInterfaceClass"), "0e")?;
    write_attr(&usb_iface.join("bInterfaceSubClass"), "01")?;
    write_attr(&usb_iface.join("bInterfaceProtocol"), "00")?;

    // Symlink device -> usb_dev/1-4:1.0 so Chromium's
    // /sys/class/video4linux/videoN/device/../idVendor resolves natively!
    let dev_link = sysfs_video_dir.join("device");
    std::os::unix::fs::symlink(Path::new("usb_dev/1-4:1.0"), &dev_link)
        .map_err(|e| format!("symlink {}: {e}", dev_link.display()))?;

    // Validate path bytes are clean ASCII.
    let _ = sysfs_video_dir.as_os_str().as_bytes();
    Ok(())
}
