//! Stage 7: Sink
//! Writes encoded MJPEG/YUYV frames to the V4L2 OUTPUT device via MMAP streaming,
//! honoring downstream backpressure with poll(POLLOUT) + non-blocking VIDIOC_DQBUF
//! and supporting atomic live mode reconfiguration on consumer VIDIOC_S_FMT.

use std::collections::VecDeque;
use std::ffi::CString;
use std::path::Path;

#[repr(C)]
struct VcamMmapBuf {
    ptr: *mut libc::c_void,
    length: u32,
}

#[repr(C)]
struct VcamV4l2Out {
    fd: libc::c_int,
    width: u32,
    height: u32,
    pixfmt: u32,
    fps: u32,
    buf_count: u32,
    bufs: [VcamMmapBuf; 16],
    streaming: libc::c_int,
}

extern "C" {
    fn vcam_v4l2_open(path: *const libc::c_char, nonblock: libc::c_int) -> libc::c_int;
    fn vcam_v4l2_out_init(ctx: *mut VcamV4l2Out, fd: libc::c_int);
    fn vcam_v4l2_out_configure(
        ctx: *mut VcamV4l2Out,
        pixfmt: u32,
        width: u32,
        height: u32,
        fps: u32,
        req_bufs: u32,
    ) -> libc::c_int;
    fn vcam_v4l2_out_set_fps(ctx: *mut VcamV4l2Out, fps: u32) -> libc::c_int;
    fn vcam_v4l2_out_poll_writable(ctx: *mut VcamV4l2Out, timeout_ms: libc::c_int) -> libc::c_int;
    fn vcam_v4l2_out_dqbuf(ctx: *mut VcamV4l2Out, out_index: *mut u32) -> libc::c_int;
    fn vcam_v4l2_out_qbuf(
        ctx: *mut VcamV4l2Out,
        index: u32,
        data: *const u8,
        len: u32,
        ts_sec: i64,
        ts_usec: i64,
        is_keyframe: libc::c_int,
    ) -> libc::c_int;
    fn vcam_v4l2_out_stop_and_free(ctx: *mut VcamV4l2Out) -> libc::c_int;
}

pub struct V4l2Sink {
    ctx: VcamV4l2Out,
    free_indices: VecDeque<u32>,
    pub pixfmt: u32,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub buf_count: u32,
    pub frames_written: u64,
    pub backpressure_drops: u64,
}

unsafe impl Send for V4l2Sink {}

impl V4l2Sink {
    pub fn open(
        dev_path: &Path,
        pixfmt: u32,
        width: u32,
        height: u32,
        fps: u32,
    ) -> Result<Self, String> {
        let cpath = CString::new(dev_path.to_string_lossy().as_bytes())
            .map_err(|_| "invalid device path")?;
        let fd = unsafe { vcam_v4l2_open(cpath.as_ptr(), 1) };
        if fd < 0 {
            return Err(format!(
                "open V4L2 device {} failed (errno {})",
                dev_path.display(),
                -fd
            ));
        }

        let mut ctx: VcamV4l2Out = unsafe { std::mem::zeroed() };
        unsafe { vcam_v4l2_out_init(&mut ctx, fd) };

        let mut sink = Self {
            ctx,
            free_indices: VecDeque::new(),
            pixfmt,
            width,
            height,
            fps,
            buf_count: 0,
            frames_written: 0,
            backpressure_drops: 0,
        };
        sink.reconfigure(pixfmt, width, height, fps)?;
        Ok(sink)
    }

    pub fn reconfigure(
        &mut self,
        pixfmt: u32,
        width: u32,
        height: u32,
        fps: u32,
    ) -> Result<(), String> {
        let count = unsafe {
            vcam_v4l2_out_configure(&mut self.ctx, pixfmt, width, height, fps, 8)
        };
        if count < 0 {
            return Err(format!(
                "v4l2 output configure ({}x{} fourcc=0x{:08x}) failed (errno {})",
                width, height, pixfmt, -count
            ));
        }
        self.buf_count = count as u32;
        self.pixfmt = pixfmt;
        self.width = width;
        self.height = height;
        self.fps = fps;
        self.free_indices.clear();
        for i in 0..self.buf_count {
            self.free_indices.push_back(i);
        }
        eprintln!(
            "[vcam:sink] configured OUTPUT {}x{}@{}fps fourcc=0x{:08x} mmap_bufs={}",
            width, height, fps, pixfmt, self.buf_count
        );
        Ok(())
    }

    pub fn set_fps(&mut self, fps: u32) -> Result<(), String> {
        let rc = unsafe { vcam_v4l2_out_set_fps(&mut self.ctx, fps) };
        if rc < 0 {
            return Err(format!("v4l2 S_PARM fps={fps} failed (errno {})", -rc));
        }
        self.fps = fps;
        Ok(())
    }

    /// Writes one encoded frame, honoring downstream backpressure.
    /// Returns `Ok(true)` if queued, `Ok(false)` if cleanly dropped due to backpressure.
    pub fn write_frame(
        &mut self,
        payload: &[u8],
        ts_sec: i64,
        ts_usec: i64,
        is_keyframe: bool,
    ) -> Result<bool, String> {
        // Reclaim a completed buffer if userspace free queue is empty.
        if self.free_indices.is_empty() {
            let ready = unsafe { vcam_v4l2_out_poll_writable(&mut self.ctx, 4) };
            if ready <= 0 {
                self.backpressure_drops += 1;
                return Ok(false);
            }
            let mut idx = 0u32;
            let dq = unsafe { vcam_v4l2_out_dqbuf(&mut self.ctx, &mut idx) };
            if dq == -libc::EAGAIN {
                // Genuine downstream backpressure (all buffers held by consumer/UDC).
                self.backpressure_drops += 1;
                return Ok(false);
            }
            if dq == -libc::EFAULT {
                // v4l2loopback resets outbufs_list in prepare_buffer_queue() whenever a
                // new capture client calls REQBUFS without changing resolution; all
                // output buffers are now unqueued and safe to reclaim.
                self.free_indices.clear();
                for i in 0..self.buf_count {
                    self.free_indices.push_back(i);
                }
            } else if dq < 0 {
                return Err(format!("VIDIOC_DQBUF(OUTPUT) failed (errno {})", -dq));
            } else {
                self.free_indices.push_back(idx);
            }
        }

        let Some(index) = self.free_indices.pop_front() else {
            self.backpressure_drops += 1;
            return Ok(false);
        };

        let q = unsafe {
            vcam_v4l2_out_qbuf(
                &mut self.ctx,
                index,
                payload.as_ptr(),
                payload.len() as u32,
                ts_sec,
                ts_usec,
                if is_keyframe { 1 } else { 0 },
            )
        };
        if q < 0 {
            self.free_indices.push_back(index);
            if q == -libc::EAGAIN || q == -libc::EBUSY {
                self.backpressure_drops += 1;
                return Ok(false);
            }
            return Err(format!("VIDIOC_QBUF(OUTPUT) failed (errno {})", -q));
        }

        self.frames_written += 1;
        Ok(true)
    }
}

impl Drop for V4l2Sink {
    fn drop(&mut self) {
        unsafe {
            vcam_v4l2_out_stop_and_free(&mut self.ctx);
            if self.ctx.fd >= 0 {
                libc::close(self.ctx.fd);
                self.ctx.fd = -1;
            }
        }
    }
}
