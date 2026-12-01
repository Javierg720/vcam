use std::fs;
use std::io::{Read, Write};
use std::mem;
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;

pub const VCAM_IPC_MAGIC: u32 = 0x56434950;
pub const VCAM_IPC_SWITCH_MODE: u32 = 1;
pub const VCAM_IPC_SET_FPS: u32 = 2;
#[allow(dead_code)]
pub const VCAM_IPC_CTRL_UPDATED: u32 = 3;
pub const VCAM_IPC_RELOAD_SOURCE: u32 = 4;

#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct VcamIpcReq {
    pub magic: u32,
    pub op: u32,
    pub pixfmt: u32,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub cid: u32,
    pub val: i32,
}

#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct VcamIpcResp {
    pub magic: u32,
    pub status: i32,
    pub pixfmt: u32,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
}

pub struct PendingIpcCmd {
    pub req: VcamIpcReq,
    pub reply: Sender<VcamIpcResp>,
}

pub struct IpcServer {
    sock_path: PathBuf,
    rx: Receiver<PendingIpcCmd>,
}

impl IpcServer {
    pub fn bind(sock_path: &Path) -> Result<Self, String> {
        if let Some(parent) = sock_path.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create ipc dir {}: {e}", parent.display()))?;
        }
        let _ = fs::remove_file(sock_path);
        let listener = UnixListener::bind(sock_path)
            .map_err(|e| format!("bind ipc socket {}: {e}", sock_path.display()))?;

        let (tx, rx) = mpsc::channel::<PendingIpcCmd>();
        thread::Builder::new()
            .name("vcam-ipc".into())
            .spawn(move || {
                for conn in listener.incoming() {
                    let Ok(mut stream) = conn else { continue };
                    let tx_clone = tx.clone();
                    handle_client(&mut stream, &tx_clone);
                }
            })
            .map_err(|e| format!("spawn ipc thread: {e}"))?;

        Ok(Self {
            sock_path: sock_path.to_path_buf(),
            rx,
        })
    }

    pub fn try_recv(&self) -> Option<PendingIpcCmd> {
        self.rx.try_recv().ok()
    }
}

impl Drop for IpcServer {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.sock_path);
    }
}

fn handle_client(stream: &mut UnixStream, tx: &Sender<PendingIpcCmd>) {
    let mut buf = [0u8; mem::size_of::<VcamIpcReq>()];
    if stream.read_exact(&mut buf).is_err() {
        return;
    }
    let req: VcamIpcReq = unsafe { mem::transmute(buf) };
    if req.magic != VCAM_IPC_MAGIC {
        return;
    }

    let (reply_tx, reply_rx) = mpsc::channel::<VcamIpcResp>();
    if tx.send(PendingIpcCmd { req, reply: reply_tx }).is_err() {
        return;
    }

    let resp = reply_rx.recv().unwrap_or(VcamIpcResp {
        magic: VCAM_IPC_MAGIC,
        status: -libc::EIO,
        pixfmt: req.pixfmt,
        width: req.width,
        height: req.height,
        fps: req.fps,
    });
    let out_bytes: [u8; mem::size_of::<VcamIpcResp>()] = unsafe { mem::transmute(resp) };
    let _ = stream.write_all(&out_bytes);
}

pub fn send_ipc_cmd(sock_path: &Path, req: &VcamIpcReq) -> Result<VcamIpcResp, String> {
    let mut stream = UnixStream::connect(sock_path)
        .map_err(|e| format!("connect ipc {}: {e}", sock_path.display()))?;
    let _ = stream.set_read_timeout(Some(std::time::Duration::from_secs(10)));
    let _ = stream.set_write_timeout(Some(std::time::Duration::from_secs(5)));

    let req_bytes: [u8; mem::size_of::<VcamIpcReq>()] = unsafe { mem::transmute(*req) };
    stream
        .write_all(&req_bytes)
        .map_err(|e| format!("ipc write: {e}"))?;

    let mut resp_bytes = [0u8; mem::size_of::<VcamIpcResp>()];
    stream
        .read_exact(&mut resp_bytes)
        .map_err(|e| format!("ipc read: {e}"))?;
    let resp: VcamIpcResp = unsafe { mem::transmute(resp_bytes) };
    if resp.magic != VCAM_IPC_MAGIC {
        return Err("invalid ipc response magic".into());
    }
    Ok(resp)
}
