/*
 * v4l2_bridge.c — Native Linux <linux/videodev2.h> V4L2 OUTPUT & CAPTURE
 * MMAP bridge compiled directly into the vcam Rust binary.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>
#include "vcam_shm.h"

uint64_t vcam_shm_c_sizeof(void) {
    return (uint64_t)sizeof(struct vcam_shm);
}

#define VCAM_MAX_MMAP_BUFS 16

struct vcam_mmap_buf {
    void    *ptr;
    uint32_t length;
};

struct vcam_v4l2_out {
    int                  fd;
    uint32_t             width;
    uint32_t             height;
    uint32_t             pixfmt;
    uint32_t             fps;
    uint32_t             buf_count;
    struct vcam_mmap_buf bufs[VCAM_MAX_MMAP_BUFS];
    int                  streaming;
};

static int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do {
        r = ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

int vcam_v4l2_open(const char *path, int nonblock) {
    int flags = O_RDWR | O_CLOEXEC | (nonblock ? O_NONBLOCK : 0);
    int fd = open(path, flags);
    if (fd < 0) return -errno;
    return fd;
}

int vcam_v4l2_stat_dev(const char *path, uint32_t *out_major, uint32_t *out_minor) {
    struct stat st;
    if (stat(path, &st) < 0) return -errno;
    if (!S_ISCHR(st.st_mode)) return -ENOTTY;
    *out_major = major(st.st_rdev);
    *out_minor = minor(st.st_rdev);
    return 0;
}

void vcam_v4l2_out_init(struct vcam_v4l2_out *ctx, int fd) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->fd = fd;
}

int vcam_v4l2_out_stop_and_free(struct vcam_v4l2_out *ctx) {
    if (ctx->fd < 0) return 0;
    if (ctx->streaming) {
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        xioctl(ctx->fd, VIDIOC_STREAMOFF, &type);
        ctx->streaming = 0;
    }
    for (uint32_t i = 0; i < ctx->buf_count && i < VCAM_MAX_MMAP_BUFS; i++) {
        if (ctx->bufs[i].ptr && ctx->bufs[i].ptr != MAP_FAILED) {
            munmap(ctx->bufs[i].ptr, ctx->bufs[i].length);
        }
        ctx->bufs[i].ptr = NULL;
        ctx->bufs[i].length = 0;
    }
    ctx->buf_count = 0;

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = 0;
    req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    req.memory = V4L2_MEMORY_MMAP;
    xioctl(ctx->fd, VIDIOC_REQBUFS, &req);
    return 0;
}

int vcam_v4l2_out_configure(struct vcam_v4l2_out *ctx, uint32_t pixfmt,
                            uint32_t width, uint32_t height, uint32_t fps,
                            uint32_t req_bufs) {
    vcam_v4l2_out_stop_and_free(ctx);

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    fmt.fmt.pix.width = width;
    fmt.fmt.pix.height = height;
    fmt.fmt.pix.pixelformat = pixfmt;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    fmt.fmt.pix.colorspace = V4L2_COLORSPACE_SRGB;
    if (pixfmt == V4L2_PIX_FMT_MJPEG) {
        fmt.fmt.pix.bytesperline = 0;
        fmt.fmt.pix.sizeimage = width * height * 2;
    } else {
        fmt.fmt.pix.bytesperline = width * 2;
        fmt.fmt.pix.sizeimage = width * height * 2;
    }

    if (xioctl(ctx->fd, VIDIOC_S_FMT, &fmt) < 0) {
        return -errno;
    }

    struct v4l2_streamparm sp;
    memset(&sp, 0, sizeof(sp));
    sp.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    sp.parm.output.timeperframe.numerator = 1;
    sp.parm.output.timeperframe.denominator = fps > 0 ? fps : 30;
    xioctl(ctx->fd, VIDIOC_S_PARM, &sp);

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = (req_bufs > VCAM_MAX_MMAP_BUFS) ? VCAM_MAX_MMAP_BUFS : req_bufs;
    req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(ctx->fd, VIDIOC_REQBUFS, &req) < 0) {
        return -errno;
    }
    if (req.count < 1 || req.count > VCAM_MAX_MMAP_BUFS) {
        return -ENOMEM;
    }

    for (uint32_t i = 0; i < req.count; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (xioctl(ctx->fd, VIDIOC_QUERYBUF, &buf) < 0) {
            int err = -errno;
            ctx->buf_count = i;
            vcam_v4l2_out_stop_and_free(ctx);
            return err;
        }
        void *p = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                       ctx->fd, buf.m.offset);
        if (p == MAP_FAILED) {
            int err = -errno;
            ctx->buf_count = i;
            vcam_v4l2_out_stop_and_free(ctx);
            return err;
        }
        ctx->bufs[i].ptr = p;
        ctx->bufs[i].length = buf.length;
    }

    ctx->buf_count = req.count;
    ctx->width = fmt.fmt.pix.width;
    ctx->height = fmt.fmt.pix.height;
    ctx->pixfmt = fmt.fmt.pix.pixelformat;
    ctx->fps = fps > 0 ? fps : 30;

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    if (xioctl(ctx->fd, VIDIOC_STREAMON, &type) < 0) {
        int err = -errno;
        vcam_v4l2_out_stop_and_free(ctx);
        return err;
    }
    ctx->streaming = 1;
    return (int)ctx->buf_count;
}

int vcam_v4l2_out_set_fps(struct vcam_v4l2_out *ctx, uint32_t fps) {
    struct v4l2_streamparm sp;
    memset(&sp, 0, sizeof(sp));
    sp.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    sp.parm.output.timeperframe.numerator = 1;
    sp.parm.output.timeperframe.denominator = fps > 0 ? fps : 30;
    if (xioctl(ctx->fd, VIDIOC_S_PARM, &sp) < 0) return -errno;
    ctx->fps = fps;
    return 0;
}

int vcam_v4l2_out_poll_writable(struct vcam_v4l2_out *ctx, int timeout_ms) {
    struct pollfd pfd;
    pfd.fd = ctx->fd;
    pfd.events = POLLOUT | POLLWRNORM;
    pfd.revents = 0;
    int r = poll(&pfd, 1, timeout_ms);
    if (r < 0) return -errno;
    if (r == 0) return 0;
    return (pfd.revents & (POLLOUT | POLLWRNORM)) ? 1 : 0;
}

int vcam_v4l2_out_dqbuf(struct vcam_v4l2_out *ctx, uint32_t *out_index) {
    struct v4l2_buffer buf;
    memset(&buf, 0, sizeof(buf));
    buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    buf.memory = V4L2_MEMORY_MMAP;
    if (xioctl(ctx->fd, VIDIOC_DQBUF, &buf) < 0) {
        return -errno;
    }
    *out_index = buf.index;
    return 0;
}

int vcam_v4l2_out_qbuf(struct vcam_v4l2_out *ctx, uint32_t index,
                       const uint8_t *data, uint32_t len,
                       int64_t ts_sec, int64_t ts_usec, int is_keyframe) {
    if (index >= ctx->buf_count) return -EINVAL;
    if (len > ctx->bufs[index].length) return -ENOSPC;
    memcpy(ctx->bufs[index].ptr, data, len);

    struct v4l2_buffer buf;
    memset(&buf, 0, sizeof(buf));
    buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.bytesused = len;
    buf.field = V4L2_FIELD_NONE;
    buf.timestamp.tv_sec = (time_t)ts_sec;
    buf.timestamp.tv_usec = (suseconds_t)ts_usec;
    buf.flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    if (is_keyframe) {
        buf.flags |= V4L2_BUF_FLAG_KEYFRAME;
    }
    if (xioctl(ctx->fd, VIDIOC_QBUF, &buf) < 0) {
        return -errno;
    }
    return 0;
}

/* ==================== V4L2 CAPTURE MMAP helpers (for live V4L2 source & capture-raw) ==================== */

struct vcam_v4l2_cap {
    int                  fd;
    uint32_t             width;
    uint32_t             height;
    uint32_t             pixfmt;
    uint32_t             buf_count;
    struct vcam_mmap_buf bufs[VCAM_MAX_MMAP_BUFS];
    int                  streaming;
};

void vcam_v4l2_cap_close(struct vcam_v4l2_cap *ctx);

int vcam_v4l2_cap_open(struct vcam_v4l2_cap *ctx, const char *path,
                       uint32_t pixfmt, uint32_t width, uint32_t height, uint32_t fps) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (ctx->fd < 0) return -errno;

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = width;
    fmt.fmt.pix.height = height;
    fmt.fmt.pix.pixelformat = pixfmt;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (xioctl(ctx->fd, VIDIOC_S_FMT, &fmt) < 0) {
        int err = -errno;
        close(ctx->fd);
        ctx->fd = -1;
        return err;
    }
    ctx->width = fmt.fmt.pix.width;
    ctx->height = fmt.fmt.pix.height;
    ctx->pixfmt = fmt.fmt.pix.pixelformat;

    if (fps > 0) {
        struct v4l2_streamparm sp;
        memset(&sp, 0, sizeof(sp));
        sp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        sp.parm.capture.timeperframe.numerator = 1;
        sp.parm.capture.timeperframe.denominator = fps;
        xioctl(ctx->fd, VIDIOC_S_PARM, &sp);
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(ctx->fd, VIDIOC_REQBUFS, &req) < 0) {
        int err = -errno;
        close(ctx->fd);
        ctx->fd = -1;
        return err;
    }
    if (req.count > VCAM_MAX_MMAP_BUFS) req.count = VCAM_MAX_MMAP_BUFS;

    for (uint32_t i = 0; i < req.count; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (xioctl(ctx->fd, VIDIOC_QUERYBUF, &buf) < 0) {
            int err = -errno;
            ctx->buf_count = i;
            vcam_v4l2_cap_close(ctx);
            return err;
        }
        void *p = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                       ctx->fd, buf.m.offset);
        if (p == MAP_FAILED) {
            int err = -errno;
            ctx->buf_count = i;
            vcam_v4l2_cap_close(ctx);
            return err;
        }
        ctx->bufs[i].ptr = p;
        ctx->bufs[i].length = buf.length;
        if (xioctl(ctx->fd, VIDIOC_QBUF, &buf) < 0) {
            int err = -errno;
            ctx->buf_count = i + 1;
            vcam_v4l2_cap_close(ctx);
            return err;
        }
    }
    ctx->buf_count = req.count;

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(ctx->fd, VIDIOC_STREAMON, &type) < 0) {
        int err = -errno;
        vcam_v4l2_cap_close(ctx);
        return err;
    }
    ctx->streaming = 1;
    return 0;
}

int vcam_v4l2_cap_read(struct vcam_v4l2_cap *ctx, uint8_t *dst, uint32_t dst_cap,
                       uint32_t *out_len, int timeout_ms) {
    struct pollfd pfd;
    pfd.fd = ctx->fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    int r = poll(&pfd, 1, timeout_ms);
    if (r < 0) return -errno;
    if (r == 0) return -EAGAIN;

    struct v4l2_buffer buf;
    memset(&buf, 0, sizeof(buf));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    if (xioctl(ctx->fd, VIDIOC_DQBUF, &buf) < 0) return -errno;

    uint32_t copy_len = buf.bytesused;
    if (copy_len > ctx->bufs[buf.index].length) copy_len = ctx->bufs[buf.index].length;
    if (copy_len > dst_cap) copy_len = dst_cap;
    memcpy(dst, ctx->bufs[buf.index].ptr, copy_len);
    *out_len = copy_len;

    if (xioctl(ctx->fd, VIDIOC_QBUF, &buf) < 0) return -errno;
    return 0;
}

void vcam_v4l2_cap_close(struct vcam_v4l2_cap *ctx) {
    if (ctx->fd < 0) return;
    if (ctx->streaming) {
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        xioctl(ctx->fd, VIDIOC_STREAMOFF, &type);
        ctx->streaming = 0;
    }
    for (uint32_t i = 0; i < ctx->buf_count && i < VCAM_MAX_MMAP_BUFS; i++) {
        if (ctx->bufs[i].ptr && ctx->bufs[i].ptr != MAP_FAILED) {
            munmap(ctx->bufs[i].ptr, ctx->bufs[i].length);
        }
    }
    close(ctx->fd);
    ctx->fd = -1;
}

int vcam_v4l2_query_capture_fmt(const char *path, uint32_t *out_w, uint32_t *out_h,
                                uint32_t *out_pixfmt) {
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -errno;
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    int rc = xioctl(fd, VIDIOC_G_FMT, &fmt);
    int err = errno;
    close(fd);
    if (rc < 0) return -err;
    if (out_w) *out_w = fmt.fmt.pix.width;
    if (out_h) *out_h = fmt.fmt.pix.height;
    if (out_pixfmt) *out_pixfmt = fmt.fmt.pix.pixelformat;
    return 0;
}
