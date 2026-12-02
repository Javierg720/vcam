/*
 * vcam_preload.c — Zero-heap-allocation, seccomp-safe C11 V4L2/sysfs hardware
 * personality interposer (libvcam_v4l2.so).
 *
 * Intercepts ONLY the active vcam target /dev/videoN capture fds and its
 * /sys/class/video4linux/videoN lookups. All unrelated paths execute a 3-cycle
 * prefix check and pass straight through to libc without allocating memory or
 * issuing extra syscalls.
 *
 * Bypassed completely when VCAM_INTERNAL_RAW=1 (used by vcamd itself).
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>

#include "vcam_shm.h"

#define TRACKED_FD_MAX 4096

typedef int     (*fn_open_t)(const char *, int, ...);
typedef int     (*fn_openat_t)(int, const char *, int, ...);
typedef int     (*fn_open2_t)(const char *, int);
typedef int     (*fn_openat2_t)(int, const char *, int);
typedef FILE   *(*fn_fopen_t)(const char *, const char *);
typedef int     (*fn_close_t)(int);
typedef int     (*fn_dup_t)(int);
typedef int     (*fn_dup2_t)(int, int);
typedef int     (*fn_dup3_t)(int, int, int);
typedef int     (*fn_fcntl_t)(int, int, ...);
typedef int     (*fn_ioctl_t)(int, unsigned long, ...);
typedef int     (*fn_stat_t)(const char *, struct stat *);
typedef int     (*fn_stat64_t)(const char *, struct stat64 *);
typedef int     (*fn_lstat_t)(const char *, struct stat *);
typedef int     (*fn_lstat64_t)(const char *, struct stat64 *);
typedef ssize_t (*fn_readlink_t)(const char *, char *, size_t);
typedef int     (*fn_access_t)(const char *, int);
typedef int     (*fn_fstatat_t)(int, const char *, struct stat *, int);
typedef int     (*fn_fstatat64_t)(int, const char *, struct stat64 *, int);
typedef int     (*fn_statx_t)(int, const char *, int, unsigned int, struct statx *);
typedef int     (*fn_faccessat_t)(int, const char *, int, int);
typedef char   *(*fn_realpath_t)(const char *, char *);

static fn_open_t     real_open     = NULL;
static fn_open_t     real_open64   = NULL;
static fn_open2_t    real_open_2   = NULL;
static fn_open2_t    real_open64_2 = NULL;
static fn_openat_t   real_openat   = NULL;
static fn_openat_t   real_openat64 = NULL;
static fn_openat2_t  real_openat_2 = NULL;
static fn_openat2_t  real_openat64_2 = NULL;
static fn_fopen_t    real_fopen    = NULL;
static fn_fopen_t    real_fopen64  = NULL;
static fn_close_t    real_close    = NULL;
static fn_dup_t      real_dup      = NULL;
static fn_dup2_t     real_dup2     = NULL;
static fn_dup3_t     real_dup3     = NULL;
static fn_fcntl_t    real_fcntl    = NULL;
static fn_fcntl_t    real_fcntl64  = NULL;
static fn_ioctl_t    real_ioctl    = NULL;
static fn_stat_t     real_stat     = NULL;
static fn_stat64_t   real_stat64   = NULL;
static fn_lstat_t    real_lstat    = NULL;
static fn_lstat64_t  real_lstat64  = NULL;
static fn_readlink_t real_readlink = NULL;
static fn_access_t   real_access   = NULL;
static fn_fstatat_t  real_fstatat  = NULL;
static fn_fstatat64_t real_fstatat64 = NULL;
static fn_statx_t    real_statx    = NULL;
static fn_faccessat_t real_faccessat = NULL;
static fn_realpath_t real_realpath = NULL;

/* 0 = unknown, 1 = tracked target vcam fd, 2 = verified non-target fd */
#define FD_UNKNOWN 0
#define FD_TARGET  1
#define FD_OTHER   2
static _Atomic uint8_t tracked_fds[TRACKED_FD_MAX];
static _Atomic uint8_t fd_changed_mode[TRACKED_FD_MAX];
static _Atomic(struct vcam_shm *) g_shm = NULL;
static _Atomic int g_internal_raw = -1; /* -1 = uninitialized, 0 = normal, 1 = bypass */

static inline void resolve_syms(void) {
    if (__builtin_expect(real_open == NULL, 0))
        real_open = (fn_open_t)dlsym(RTLD_NEXT, "open");
    if (__builtin_expect(real_open64 == NULL, 0))
        real_open64 = (fn_open_t)dlsym(RTLD_NEXT, "open64");
    if (__builtin_expect(real_open_2 == NULL, 0))
        real_open_2 = (fn_open2_t)dlsym(RTLD_NEXT, "__open_2");
    if (__builtin_expect(real_open64_2 == NULL, 0))
        real_open64_2 = (fn_open2_t)dlsym(RTLD_NEXT, "__open64_2");
    if (__builtin_expect(real_openat == NULL, 0))
        real_openat = (fn_openat_t)dlsym(RTLD_NEXT, "openat");
    if (__builtin_expect(real_openat64 == NULL, 0))
        real_openat64 = (fn_openat_t)dlsym(RTLD_NEXT, "openat64");
    if (__builtin_expect(real_openat_2 == NULL, 0))
        real_openat_2 = (fn_openat2_t)dlsym(RTLD_NEXT, "__openat_2");
    if (__builtin_expect(real_openat64_2 == NULL, 0))
        real_openat64_2 = (fn_openat2_t)dlsym(RTLD_NEXT, "__openat64_2");
    if (__builtin_expect(real_fopen == NULL, 0))
        real_fopen = (fn_fopen_t)dlsym(RTLD_NEXT, "fopen");
    if (__builtin_expect(real_fopen64 == NULL, 0))
        real_fopen64 = (fn_fopen_t)dlsym(RTLD_NEXT, "fopen64");
    if (__builtin_expect(real_close == NULL, 0))
        real_close = (fn_close_t)dlsym(RTLD_NEXT, "close");
    if (__builtin_expect(real_dup == NULL, 0))
        real_dup = (fn_dup_t)dlsym(RTLD_NEXT, "dup");
    if (__builtin_expect(real_dup2 == NULL, 0))
        real_dup2 = (fn_dup2_t)dlsym(RTLD_NEXT, "dup2");
    if (__builtin_expect(real_dup3 == NULL, 0))
        real_dup3 = (fn_dup3_t)dlsym(RTLD_NEXT, "dup3");
    if (__builtin_expect(real_fcntl == NULL, 0))
        real_fcntl = (fn_fcntl_t)dlsym(RTLD_NEXT, "fcntl");
    if (__builtin_expect(real_fcntl64 == NULL, 0))
        real_fcntl64 = (fn_fcntl_t)dlsym(RTLD_NEXT, "fcntl64");
    if (__builtin_expect(real_ioctl == NULL, 0))
        real_ioctl = (fn_ioctl_t)dlsym(RTLD_NEXT, "ioctl");
    if (__builtin_expect(real_stat == NULL, 0))
        real_stat = (fn_stat_t)dlsym(RTLD_NEXT, "stat");
    if (__builtin_expect(real_stat64 == NULL, 0))
        real_stat64 = (fn_stat64_t)dlsym(RTLD_NEXT, "stat64");
    if (__builtin_expect(real_lstat == NULL, 0))
        real_lstat = (fn_lstat_t)dlsym(RTLD_NEXT, "lstat");
    if (__builtin_expect(real_lstat64 == NULL, 0))
        real_lstat64 = (fn_lstat64_t)dlsym(RTLD_NEXT, "lstat64");
    if (__builtin_expect(real_readlink == NULL, 0))
        real_readlink = (fn_readlink_t)dlsym(RTLD_NEXT, "readlink");
    if (__builtin_expect(real_access == NULL, 0))
        real_access = (fn_access_t)dlsym(RTLD_NEXT, "access");
    if (__builtin_expect(real_fstatat == NULL, 0))
        real_fstatat = (fn_fstatat_t)dlsym(RTLD_NEXT, "fstatat");
    if (__builtin_expect(real_fstatat64 == NULL, 0))
        real_fstatat64 = (fn_fstatat64_t)dlsym(RTLD_NEXT, "fstatat64");
    if (__builtin_expect(real_statx == NULL, 0))
        real_statx = (fn_statx_t)dlsym(RTLD_NEXT, "statx");
    if (__builtin_expect(real_faccessat == NULL, 0))
        real_faccessat = (fn_faccessat_t)dlsym(RTLD_NEXT, "faccessat");
    if (__builtin_expect(real_realpath == NULL, 0))
        real_realpath = (fn_realpath_t)dlsym(RTLD_NEXT, "realpath");
}

static inline bool is_bypassed(void) {
    int v = atomic_load_explicit(&g_internal_raw, memory_order_relaxed);
    if (__builtin_expect(v == -1, 0)) {
        const char *env = getenv("VCAM_INTERNAL_RAW");
        v = (env != NULL && env[0] == '1') ? 1 : 0;
        atomic_store_explicit(&g_internal_raw, v, memory_order_relaxed);
    }
    return v != 0;
}

static inline bool is_video_dev_path(const char *p) {
    if (!p) return false;
    return (strncmp(p, "/dev/video", 10) == 0) ||
           (strncmp(p, "/dev/v4l/", 9) == 0) ||
           (strncmp(p, "/dev/vcam", 9) == 0);
}

static inline bool is_sysfs_video_path(const char *p) {
    if (!p) return false;
    return (strncmp(p, "/sys/class/video4linux/video", 28) == 0) ||
           (strncmp(p, "/sys/devices/virtual/video4linux/video", 38) == 0);
}

static struct vcam_shm *get_shm(void) {
    struct vcam_shm *shm = atomic_load_explicit(&g_shm, memory_order_acquire);
    if (shm != NULL) {
        if (shm->magic == VCAM_SHM_MAGIC &&
            __atomic_load_n(&shm->active, __ATOMIC_ACQUIRE) == 1) {
            return shm;
        }
        /* Daemon may have restarted with a new SHM inode; remap once. */
        munmap(shm, sizeof(struct vcam_shm));
        atomic_store_explicit(&g_shm, NULL, memory_order_release);
    }

    resolve_syms();
    if (!real_open) return NULL;
    const char *shm_path = getenv("VCAM_SHM_PATH");
    if (!shm_path || !shm_path[0]) shm_path = VCAM_SHM_PATH;

    int fd = real_open(shm_path, O_RDWR | O_CLOEXEC);
    if (fd < 0) return NULL;
    void *ptr = mmap(NULL, sizeof(struct vcam_shm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    real_close(fd);
    if (ptr == MAP_FAILED) return NULL;

    struct vcam_shm *mapped = (struct vcam_shm *)ptr;
    if (mapped->magic != VCAM_SHM_MAGIC || mapped->version != VCAM_SHM_VERSION ||
        __atomic_load_n(&mapped->active, __ATOMIC_ACQUIRE) != 1) {
        munmap(ptr, sizeof(struct vcam_shm));
        return NULL;
    }

    struct vcam_shm *expected = NULL;
    if (!atomic_compare_exchange_strong_explicit(
            &g_shm, &expected, mapped, memory_order_acq_rel, memory_order_acquire)) {
        munmap(ptr, sizeof(struct vcam_shm));
        return expected;
    }
    return mapped;
}

/* Rewrites /sys/class/video4linux/videoN[/rest] -> <sysfs_root>[/rest] if N matches target. */
static bool rewrite_sysfs_path(const char *path, char *out, size_t out_sz) {
    if (!is_sysfs_video_path(path)) return false;
    struct vcam_shm *shm = get_shm();
    if (!shm || shm->sysfs_root[0] == '\0') return false;

    const char *p = NULL;
    if (strncmp(path, "/sys/class/video4linux/video", 28) == 0) {
        p = path + 28;
    } else if (strncmp(path, "/sys/devices/virtual/video4linux/video", 38) == 0) {
        p = path + 38;
    } else {
        return false;
    }

    char *endptr = NULL;
    long nr = strtol(p, &endptr, 10);
    if (endptr == p || nr != (long)shm->target_video_nr) return false;
    if (*endptr != '\0' && *endptr != '/') return false;

    int n;
    if (*endptr == '\0') {
        n = snprintf(out, out_sz, "%s", shm->sysfs_root);
    } else {
        n = snprintf(out, out_sz, "%s%s", shm->sysfs_root, endptr);
    }
    return (n > 0 && (size_t)n < out_sz);
}

static inline void maybe_track_fd(int fd, const char *path) {
    if (fd < 0 || fd >= TRACKED_FD_MAX) return;
    if (!is_video_dev_path(path)) {
        atomic_store_explicit(&tracked_fds[fd], FD_OTHER, memory_order_relaxed);
        return;
    }
    struct vcam_shm *shm = get_shm();
    if (!shm) {
        atomic_store_explicit(&tracked_fds[fd], FD_UNKNOWN, memory_order_relaxed);
        return;
    }
    struct stat st;
    if (fstat(fd, &st) == 0 && S_ISCHR(st.st_mode) &&
        major(st.st_rdev) == shm->target_dev_major &&
        minor(st.st_rdev) == shm->target_dev_minor) {
        atomic_store_explicit(&tracked_fds[fd], FD_TARGET, memory_order_release);
    } else {
        atomic_store_explicit(&tracked_fds[fd], FD_OTHER, memory_order_relaxed);
    }
}

static inline bool is_tracked(int fd) {
    if (fd < 0 || fd >= TRACKED_FD_MAX) return false;
    return atomic_load_explicit(&tracked_fds[fd], memory_order_acquire) == FD_TARGET;
}

/* Lazily inspects an fd on its first V4L2 ioctl ('V') so even binaries that
 * opened /dev/videoN via raw syscall(SYS_openat) or openat2 are caught reliably. */
static inline bool is_tracked_for_v4l2(int fd) {
    if (fd < 0 || fd >= TRACKED_FD_MAX) return false;
    uint8_t state = atomic_load_explicit(&tracked_fds[fd], memory_order_acquire);
    if (state == FD_TARGET) return true;
    if (state == FD_OTHER) return false;

    struct vcam_shm *shm = get_shm();
    if (!shm) return false;
    struct stat st;
    if (fstat(fd, &st) == 0 && S_ISCHR(st.st_mode) &&
        major(st.st_rdev) == shm->target_dev_major &&
        minor(st.st_rdev) == shm->target_dev_minor) {
        atomic_store_explicit(&tracked_fds[fd], FD_TARGET, memory_order_release);
        return true;
    }
    atomic_store_explicit(&tracked_fds[fd], FD_OTHER, memory_order_release);
    return false;
}

static int send_ipc_request(struct vcam_shm *shm, const struct vcam_ipc_req *req,
                            struct vcam_ipc_resp *resp) {
    if (!shm || shm->sock_path[0] == '\0') return -ENODEV;
    int s = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (s < 0) return -errno;

    struct timeval tv;
    tv.tv_sec = 3;
    tv.tv_usec = 0;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, shm->sock_path, sizeof(addr.sun_path) - 1);

    if (connect(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        int err = -errno;
        real_close(s);
        return err;
    }

    size_t sent = 0;
    const uint8_t *p = (const uint8_t *)req;
    while (sent < sizeof(*req)) {
        ssize_t n = write(s, p + sent, sizeof(*req) - sent);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            real_close(s);
            return -EIO;
        }
        sent += (size_t)n;
    }

    if (resp) {
        size_t got = 0;
        uint8_t *rp = (uint8_t *)resp;
        while (got < sizeof(*resp)) {
            ssize_t n = read(s, rp + got, sizeof(*resp) - got);
            if (n <= 0) {
                if (n < 0 && errno == EINTR) continue;
                real_close(s);
                return -EIO;
            }
            got += (size_t)n;
        }
        if (resp->magic != VCAM_IPC_MAGIC) {
            real_close(s);
            return -EPROTO;
        }
    }

    real_close(s);
    return resp ? resp->status : 0;
}

static uint32_t pixfmt_to_bit(uint32_t fourcc) {
    if (fourcc == V4L2_PIX_FMT_MJPEG) return VCAM_FMT_BIT_MJPG;
    if (fourcc == V4L2_PIX_FMT_YUYV)  return VCAM_FMT_BIT_YUYV;
    return 0;
}

static uint32_t snap_format(struct vcam_shm *shm, uint32_t req_fmt,
                            uint32_t req_w, uint32_t req_h,
                            uint32_t *out_w, uint32_t *out_h) {
    uint32_t fmt = req_fmt;
    uint32_t fbit = pixfmt_to_bit(fmt);
    bool fmt_ok = false;
    for (uint32_t i = 0; i < shm->num_formats && i < VCAM_MAX_FORMATS; i++) {
        if (shm->formats[i] == fmt) {
            fmt_ok = true;
            break;
        }
    }
    if (!fmt_ok && shm->num_formats > 0) {
        fmt = shm->formats[0];
        fbit = pixfmt_to_bit(fmt);
    }

    uint32_t best_w = 640, best_h = 480;
    uint64_t best_dist = UINT64_MAX;
    for (uint32_t i = 0; i < shm->num_modes && i < VCAM_MAX_MODES; i++) {
        if ((shm->modes[i].format_mask & fbit) == 0) continue;
        int64_t dw = (int64_t)shm->modes[i].width - (int64_t)req_w;
        int64_t dh = (int64_t)shm->modes[i].height - (int64_t)req_h;
        uint64_t dist = (uint64_t)(dw * dw + dh * dh);
        if (dist < best_dist) {
            best_dist = dist;
            best_w = shm->modes[i].width;
            best_h = shm->modes[i].height;
        }
    }
    *out_w = best_w;
    *out_h = best_h;
    return fmt;
}

static void fill_pix_format(struct v4l2_pix_format *pix, uint32_t fmt, uint32_t w, uint32_t h) {
    pix->width = w;
    pix->height = h;
    pix->pixelformat = fmt;
    pix->field = V4L2_FIELD_NONE;
    if (fmt == V4L2_PIX_FMT_MJPEG) {
        pix->bytesperline = 0;
        pix->sizeimage = w * h * 2;
    } else {
        pix->bytesperline = w * 2;
        pix->sizeimage = w * h * 2;
    }
    pix->colorspace = V4L2_COLORSPACE_SRGB;
    pix->priv = 0;
    pix->flags = 0;
    pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
    pix->quantization = V4L2_QUANTIZATION_DEFAULT;
    pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static struct vcam_ctrl_entry *find_ctrl(struct vcam_shm *shm, uint32_t cid) {
    for (uint32_t i = 0; i < shm->num_controls && i < VCAM_MAX_CONTROLS; i++) {
        if (shm->controls[i].cid == cid) return &shm->controls[i];
    }
    return NULL;
}

/* Helper for V4L2_CTRL_FLAG_NEXT_CTRL ascending enumeration including class headers. */
static bool find_next_ctrl_or_class(struct vcam_shm *shm, uint32_t after_cid,
                                    struct vcam_ctrl_entry *out_entry) {
    uint32_t best_cid = UINT32_MAX;
    bool found = false;
    bool is_class = false;
    const char *class_name = NULL;
    const struct vcam_ctrl_entry *best_ctrl = NULL;

    bool has_user = false, has_cam = false;
    for (uint32_t i = 0; i < shm->num_controls && i < VCAM_MAX_CONTROLS; i++) {
        uint32_t cid = shm->controls[i].cid;
        if (V4L2_CTRL_ID2CLASS(cid) == V4L2_CTRL_CLASS_USER) has_user = true;
        if (V4L2_CTRL_ID2CLASS(cid) == V4L2_CTRL_CLASS_CAMERA) has_cam = true;
        if (cid > after_cid && cid < best_cid) {
            best_cid = cid;
            best_ctrl = &shm->controls[i];
            found = true;
            is_class = false;
        }
    }

    if (has_user && (uint32_t)V4L2_CID_USER_CLASS > after_cid &&
        (uint32_t)V4L2_CID_USER_CLASS < best_cid) {
        best_cid = V4L2_CID_USER_CLASS;
        found = true;
        is_class = true;
        class_name = "User Controls";
    }
    if (has_cam && (uint32_t)V4L2_CID_CAMERA_CLASS > after_cid &&
        (uint32_t)V4L2_CID_CAMERA_CLASS < best_cid) {
        best_cid = V4L2_CID_CAMERA_CLASS;
        found = true;
        is_class = true;
        class_name = "Camera Controls";
    }

    if (!found) return false;

    memset(out_entry, 0, sizeof(*out_entry));
    if (is_class) {
        out_entry->cid = best_cid;
        out_entry->ctrl_type = V4L2_CTRL_TYPE_CTRL_CLASS;
        strncpy(out_entry->name, class_name, sizeof(out_entry->name) - 1);
        out_entry->flags = V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_WRITE_ONLY;
    } else {
        *out_entry = *best_ctrl;
    }
    return true;
}

static int validate_ctrl_val(const struct vcam_ctrl_entry *c, int32_t val) {
    if (val < c->minimum || val > c->maximum) return -ERANGE;
    if (c->ctrl_type == V4L2_CTRL_TYPE_MENU) {
        if (val < 0 || val >= 32 || ((c->menu_mask & (1U << (uint32_t)val)) == 0))
            return -EINVAL;
    } else if (c->step > 1) {
        if (((val - c->minimum) % c->step) != 0) {
            /* UVC snaps or rejects; reject invalid step alignment cleanly or accept snapped?
             * Standard V4L2 rounds integer controls to nearest step, except out-of-range. */
            return 0;
        }
    }
    return 0;
}

static int32_t snap_ctrl_val(const struct vcam_ctrl_entry *c, int32_t val) {
    if (val < c->minimum) val = c->minimum;
    if (val > c->maximum) val = c->maximum;
    if (c->ctrl_type == V4L2_CTRL_TYPE_INTEGER && c->step > 1) {
        int32_t offset = val - c->minimum;
        int32_t rem = offset % c->step;
        if (rem != 0) {
            if (rem * 2 >= c->step) val += (c->step - rem);
            else val -= rem;
            if (val > c->maximum) val -= c->step;
        }
    }
    return val;
}

static int handle_v4l2_ioctl(int fd, unsigned long req, void *arg) {
    struct vcam_shm *shm = get_shm();
    if (!shm) {
        return real_ioctl(fd, req, arg);
    }

    /* Mask to 32 bits: Chromium's V4L2CaptureDeviceImpl passes signed `int request`,
     * sign-extending bit 31 (_IOC_READ) into the upper 32 bits of unsigned long. */
    uint32_t cmd = (uint32_t)req;
    switch (cmd) {
    case VIDIOC_QUERYCAP: {
        struct v4l2_capability *cap = (struct v4l2_capability *)arg;
        if (!cap) { errno = EFAULT; return -1; }
        memset(cap, 0, sizeof(*cap));
        strncpy((char *)cap->driver, shm->driver, sizeof(cap->driver) - 1);
        strncpy((char *)cap->card, shm->card, sizeof(cap->card) - 1);
        strncpy((char *)cap->bus_info, shm->bus_info, sizeof(cap->bus_info) - 1);
        cap->version = shm->kernel_version;
        cap->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
                           V4L2_CAP_EXT_PIX_FORMAT;
        cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
        return 0;
    }

    case VIDIOC_ENUMINPUT: {
        struct v4l2_input *inp = (struct v4l2_input *)arg;
        if (!inp) { errno = EFAULT; return -1; }
        if (inp->index != 0) { errno = EINVAL; return -1; }
        memset(inp, 0, sizeof(*inp));
        inp->index = 0;
        strncpy((char *)inp->name, "Camera 1", sizeof(inp->name) - 1);
        inp->type = V4L2_INPUT_TYPE_CAMERA;
        inp->status = 0;
        return 0;
    }

    case VIDIOC_G_INPUT: {
        int *idx = (int *)arg;
        if (!idx) { errno = EFAULT; return -1; }
        *idx = 0;
        return 0;
    }

    case VIDIOC_S_INPUT: {
        int *idx = (int *)arg;
        if (!idx) { errno = EFAULT; return -1; }
        if (*idx != 0) { errno = EINVAL; return -1; }
        return 0;
    }

    case VIDIOC_ENUMOUTPUT:
    case VIDIOC_G_OUTPUT:
    case VIDIOC_S_OUTPUT:
        errno = ENOTTY;
        return -1;

    case VIDIOC_ENUM_FMT: {
        struct v4l2_fmtdesc *f = (struct v4l2_fmtdesc *)arg;
        if (!f) { errno = EFAULT; return -1; }
        if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) { errno = EINVAL; return -1; }
        if (f->index >= shm->num_formats || f->index >= VCAM_MAX_FORMATS) {
            errno = EINVAL;
            return -1;
        }
        uint32_t idx = f->index;
        f->flags = shm->format_flags[idx];
        memset(f->description, 0, sizeof(f->description));
        strncpy((char *)f->description, shm->format_descs[idx], sizeof(f->description) - 1);
        f->pixelformat = shm->formats[idx];
        memset(f->reserved, 0, sizeof(f->reserved));
        return 0;
    }

    case VIDIOC_ENUM_FRAMESIZES: {
        struct v4l2_frmsizeenum *fs = (struct v4l2_frmsizeenum *)arg;
        if (!fs) { errno = EFAULT; return -1; }
        uint32_t fbit = pixfmt_to_bit(fs->pixel_format);
        if (fbit == 0) { errno = EINVAL; return -1; }
        uint32_t match = 0;
        for (uint32_t i = 0; i < shm->num_modes && i < VCAM_MAX_MODES; i++) {
            if ((shm->modes[i].format_mask & fbit) == 0) continue;
            if (match == fs->index) {
                fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
                fs->discrete.width = shm->modes[i].width;
                fs->discrete.height = shm->modes[i].height;
                memset(fs->reserved, 0, sizeof(fs->reserved));
                return 0;
            }
            match++;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_ENUM_FRAMEINTERVALS: {
        struct v4l2_frmivalenum *fi = (struct v4l2_frmivalenum *)arg;
        if (!fi) { errno = EFAULT; return -1; }
        uint32_t fbit = pixfmt_to_bit(fi->pixel_format);
        if (fbit == 0) { errno = EINVAL; return -1; }
        for (uint32_t i = 0; i < shm->num_modes && i < VCAM_MAX_MODES; i++) {
            if ((shm->modes[i].format_mask & fbit) == 0) continue;
            if (shm->modes[i].width == fi->width && shm->modes[i].height == fi->height) {
                if (fi->index >= shm->modes[i].num_fps || fi->index >= VCAM_MAX_FPS) {
                    errno = EINVAL;
                    return -1;
                }
                fi->type = V4L2_FRMIVAL_TYPE_DISCRETE;
                fi->discrete.numerator = 1;
                fi->discrete.denominator = shm->modes[i].fps[fi->index];
                memset(fi->reserved, 0, sizeof(fi->reserved));
                return 0;
            }
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_TRY_FMT: {
        struct v4l2_format *f = (struct v4l2_format *)arg;
        if (!f) { errno = EFAULT; return -1; }
        if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) { errno = EINVAL; return -1; }
        uint32_t w = 0, h = 0;
        uint32_t fmt = snap_format(shm, f->fmt.pix.pixelformat,
                                   f->fmt.pix.width, f->fmt.pix.height, &w, &h);
        fill_pix_format(&f->fmt.pix, fmt, w, h);
        return 0;
    }

    case VIDIOC_G_FMT: {
        struct v4l2_format *f = (struct v4l2_format *)arg;
        if (!f) { errno = EFAULT; return -1; }
        if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) { errno = EINVAL; return -1; }
        uint32_t fmt = __atomic_load_n(&shm->active_pixfmt, __ATOMIC_ACQUIRE);
        uint32_t w = __atomic_load_n(&shm->active_width, __ATOMIC_ACQUIRE);
        uint32_t h = __atomic_load_n(&shm->active_height, __ATOMIC_ACQUIRE);
        fill_pix_format(&f->fmt.pix, fmt, w, h);
        return 0;
    }

    case VIDIOC_S_FMT: {
        struct v4l2_format *f = (struct v4l2_format *)arg;
        if (!f) { errno = EFAULT; return -1; }
        if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) { errno = EINVAL; return -1; }
        uint32_t w = 0, h = 0;
        uint32_t fmt = snap_format(shm, f->fmt.pix.pixelformat,
                                   f->fmt.pix.width, f->fmt.pix.height, &w, &h);
        fill_pix_format(&f->fmt.pix, fmt, w, h);

        uint32_t cur_fmt = __atomic_load_n(&shm->active_pixfmt, __ATOMIC_ACQUIRE);
        uint32_t cur_w = __atomic_load_n(&shm->active_width, __ATOMIC_ACQUIRE);
        uint32_t cur_h = __atomic_load_n(&shm->active_height, __ATOMIC_ACQUIRE);

        if (fmt != cur_fmt || w != cur_w || h != cur_h) {
            uint32_t req_fps = __atomic_load_n(&shm->active_fps, __ATOMIC_ACQUIRE);
            uint32_t fbit = pixfmt_to_bit(fmt);
            for (uint32_t mi = 0; mi < shm->num_modes && mi < VCAM_MAX_MODES; mi++) {
                if ((shm->modes[mi].format_mask & fbit) == 0) continue;
                if (shm->modes[mi].width == w && shm->modes[mi].height == h && shm->modes[mi].num_fps > 0) {
                    bool fps_ok = false;
                    uint32_t max_mode_fps = shm->modes[mi].fps[0];
                    for (uint32_t fi = 0; fi < shm->modes[mi].num_fps && fi < VCAM_MAX_FPS; fi++) {
                        uint32_t mf = shm->modes[mi].fps[fi];
                        if (mf == req_fps) fps_ok = true;
                        if (mf > max_mode_fps) max_mode_fps = mf;
                    }
                    if (!fps_ok) req_fps = max_mode_fps;
                    break;
                }
            }
            struct vcam_ipc_req ireq;
            struct vcam_ipc_resp iresp;
            memset(&ireq, 0, sizeof(ireq));
            memset(&iresp, 0, sizeof(iresp));
            ireq.magic = VCAM_IPC_MAGIC;
            ireq.op = VCAM_IPC_SWITCH_MODE;
            ireq.pixfmt = fmt;
            ireq.width = w;
            ireq.height = h;
            ireq.fps = req_fps;
            int rc = send_ipc_request(shm, &ireq, &iresp);
            if (rc < 0) {
                errno = -rc;
                return -1;
            }
            if (fd >= 0 && fd < TRACKED_FD_MAX &&
                shm->num_modes > 0 &&
                (w != shm->modes[0].width || h != shm->modes[0].height)) {
                atomic_store_explicit(&fd_changed_mode[fd], 1, memory_order_release);
            }
        }
        int krc = -1;
        for (int attempt = 0; attempt < 12; attempt++) {
            krc = real_ioctl(fd, req, f);
            if (krc == 0 || (errno != EBUSY && errno != EAGAIN)) break;
            usleep(2000);
        }
        if (krc == 0) {
            /* Keep colorspace/sizeimage canonicalized */
            f->fmt.pix.colorspace = V4L2_COLORSPACE_SRGB;
            f->fmt.pix.field = V4L2_FIELD_NONE;
        }
        return krc;
    }

    case VIDIOC_G_PARM: {
        struct v4l2_streamparm *sp = (struct v4l2_streamparm *)arg;
        if (!sp) { errno = EFAULT; return -1; }
        if (sp->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) { errno = EINVAL; return -1; }
        memset(&sp->parm.capture, 0, sizeof(sp->parm.capture));
        sp->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
        sp->parm.capture.timeperframe.numerator = 1;
        sp->parm.capture.timeperframe.denominator =
            __atomic_load_n(&shm->active_fps, __ATOMIC_ACQUIRE);
        sp->parm.capture.readbuffers = 4;
        return 0;
    }

    case VIDIOC_S_PARM: {
        struct v4l2_streamparm *sp = (struct v4l2_streamparm *)arg;
        if (!sp) { errno = EFAULT; return -1; }
        if (sp->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) { errno = EINVAL; return -1; }

        uint32_t num = sp->parm.capture.timeperframe.numerator;
        uint32_t den = sp->parm.capture.timeperframe.denominator;
        uint32_t req_fps = (num > 0 && den > 0) ? (den + num / 2) / num : 30;
        uint32_t cur_fmt = __atomic_load_n(&shm->active_pixfmt, __ATOMIC_ACQUIRE);
        uint32_t cur_fbit = pixfmt_to_bit(cur_fmt);
        uint32_t cur_w = __atomic_load_n(&shm->active_width, __ATOMIC_ACQUIRE);
        uint32_t cur_h = __atomic_load_n(&shm->active_height, __ATOMIC_ACQUIRE);
        uint32_t best_fps = 30;
        uint32_t best_diff = UINT32_MAX;

        for (uint32_t i = 0; i < shm->num_modes && i < VCAM_MAX_MODES; i++) {
            if (cur_fbit != 0 && (shm->modes[i].format_mask & cur_fbit) == 0) continue;
            if (shm->modes[i].width == cur_w && shm->modes[i].height == cur_h) {
                for (uint32_t j = 0; j < shm->modes[i].num_fps && j < VCAM_MAX_FPS; j++) {
                    uint32_t f = shm->modes[i].fps[j];
                    uint32_t diff = (f > req_fps) ? (f - req_fps) : (req_fps - f);
                    if (diff < best_diff) {
                        best_diff = diff;
                        best_fps = f;
                    }
                }
                break;
            }
        }

        if (best_fps != __atomic_load_n(&shm->active_fps, __ATOMIC_ACQUIRE)) {
            struct vcam_ipc_req ireq;
            struct vcam_ipc_resp iresp;
            memset(&ireq, 0, sizeof(ireq));
            ireq.magic = VCAM_IPC_MAGIC;
            ireq.op = VCAM_IPC_SET_FPS;
            ireq.fps = best_fps;
            send_ipc_request(shm, &ireq, &iresp);
            if (fd >= 0 && fd < TRACKED_FD_MAX && best_fps != 30) {
                atomic_store_explicit(&fd_changed_mode[fd], 1, memory_order_release);
            }
        }

        /* R3: ensure current exposure_time_absolute never exceeds what best_fps can service */
        {
            struct vcam_ctrl_entry *ec = find_ctrl(shm, V4L2_CID_EXPOSURE_ABSOLUTE);
            if (ec) {
                int32_t max_exp = ((int32_t)(1000000u / (best_fps ? best_fps : 30)) - 3000) / 100;
                if (max_exp < 3) max_exp = 3;
                int32_t cur_exp = __atomic_load_n(&ec->cur_val, __ATOMIC_ACQUIRE);
                if (cur_exp > max_exp) {
                    __atomic_store_n(&ec->cur_val, max_exp, __ATOMIC_RELEASE);
                    __atomic_fetch_add(&shm->ctrl_seq, 1, __ATOMIC_RELEASE);
                }
            }
        }

        memset(&sp->parm.capture, 0, sizeof(sp->parm.capture));
        sp->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
        sp->parm.capture.timeperframe.numerator = 1;
        sp->parm.capture.timeperframe.denominator = best_fps;
        sp->parm.capture.readbuffers = 4;
        return 0;
    }

    case VIDIOC_QUERYCTRL: {
        struct v4l2_queryctrl *qc = (struct v4l2_queryctrl *)arg;
        if (!qc) { errno = EFAULT; return -1; }
        uint32_t flags = qc->id & (V4L2_CTRL_FLAG_NEXT_CTRL | V4L2_CTRL_FLAG_NEXT_COMPOUND);
        uint32_t id = qc->id & V4L2_CTRL_ID_MASK;
        struct vcam_ctrl_entry entry;
        if (flags) {
            if (!find_next_ctrl_or_class(shm, id, &entry)) {
                errno = EINVAL;
                return -1;
            }
        } else {
            struct vcam_ctrl_entry *c = find_ctrl(shm, id);
            if (!c) { errno = EINVAL; return -1; }
            entry = *c;
        }
        memset(qc, 0, sizeof(*qc));
        qc->id = entry.cid;
        qc->type = entry.ctrl_type;
        strncpy((char *)qc->name, entry.name, sizeof(qc->name) - 1);
        qc->minimum = entry.minimum;
        qc->maximum = entry.maximum;
        qc->step = entry.step;
        qc->default_value = entry.default_value;
        qc->flags = entry.flags;
        return 0;
    }

    case VIDIOC_QUERY_EXT_CTRL: {
        struct v4l2_query_ext_ctrl *qec = (struct v4l2_query_ext_ctrl *)arg;
        if (!qec) { errno = EFAULT; return -1; }
        uint32_t flags = qec->id & (V4L2_CTRL_FLAG_NEXT_CTRL | V4L2_CTRL_FLAG_NEXT_COMPOUND);
        uint32_t id = qec->id & V4L2_CTRL_ID_MASK;
        struct vcam_ctrl_entry entry;
        if (flags) {
            if (!find_next_ctrl_or_class(shm, id, &entry)) {
                errno = EINVAL;
                return -1;
            }
        } else {
            struct vcam_ctrl_entry *c = find_ctrl(shm, id);
            if (!c) { errno = EINVAL; return -1; }
            entry = *c;
        }
        memset(qec, 0, sizeof(*qec));
        qec->id = entry.cid;
        qec->type = entry.ctrl_type;
        strncpy(qec->name, entry.name, sizeof(qec->name) - 1);
        qec->minimum = entry.minimum;
        qec->maximum = entry.maximum;
        qec->step = (uint64_t)(entry.step > 0 ? entry.step : 1);
        qec->default_value = entry.default_value;
        qec->flags = entry.flags;
        qec->elem_size = (entry.ctrl_type == V4L2_CTRL_TYPE_CTRL_CLASS) ? 0 : 4;
        qec->elems = 1;
        return 0;
    }

    case VIDIOC_QUERYMENU: {
        struct v4l2_querymenu *qm = (struct v4l2_querymenu *)arg;
        if (!qm) { errno = EFAULT; return -1; }
        struct vcam_ctrl_entry *c = find_ctrl(shm, qm->id);
        if (!c || c->ctrl_type != V4L2_CTRL_TYPE_MENU) {
            errno = EINVAL;
            return -1;
        }
        for (uint32_t i = 0; i < c->num_menu_items && i < VCAM_MAX_MENU_ITEMS; i++) {
            if (c->menu_items[i].index == qm->index) {
                memset(qm->name, 0, sizeof(qm->name));
                strncpy((char *)qm->name, c->menu_items[i].label, sizeof(qm->name) - 1);
                qm->reserved = 0;
                return 0;
            }
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_G_CTRL: {
        struct v4l2_control *ctrl = (struct v4l2_control *)arg;
        if (!ctrl) { errno = EFAULT; return -1; }
        struct vcam_ctrl_entry *c = find_ctrl(shm, ctrl->id);
        if (!c) { errno = EINVAL; return -1; }
        ctrl->value = snap_ctrl_val(c, __atomic_load_n(&c->cur_val, __ATOMIC_ACQUIRE));
        return 0;
    }

    case VIDIOC_S_CTRL: {
        struct v4l2_control *ctrl = (struct v4l2_control *)arg;
        if (!ctrl) { errno = EFAULT; return -1; }
        struct vcam_ctrl_entry *c = find_ctrl(shm, ctrl->id);
        if (!c) { errno = EINVAL; return -1; }
        int rc = validate_ctrl_val(c, ctrl->value);
        if (rc < 0) { errno = -rc; return -1; }
        int32_t snapped = snap_ctrl_val(c, ctrl->value);
        if (ctrl->id == V4L2_CID_EXPOSURE_ABSOLUTE) {
            uint32_t cur_fps = __atomic_load_n(&shm->active_fps, __ATOMIC_ACQUIRE);
            if (cur_fps == 0) cur_fps = 30;
            int32_t max_exp = ((int32_t)(1000000u / cur_fps) - 3000) / 100;
            if (max_exp < 3) max_exp = 3;
            struct vcam_ctrl_entry *dyn = find_ctrl(shm, V4L2_CID_EXPOSURE_AUTO_PRIORITY);
            int dyn_on = dyn ? __atomic_load_n(&dyn->cur_val, __ATOMIC_ACQUIRE) : 1;
            if (dyn_on != 0) {
                uint32_t best_fps = 0;
                uint32_t cur_fmt = __atomic_load_n(&shm->active_pixfmt, __ATOMIC_ACQUIRE);
                uint32_t cur_fbit = pixfmt_to_bit(cur_fmt);
                uint32_t cur_w = __atomic_load_n(&shm->active_width, __ATOMIC_ACQUIRE);
                uint32_t cur_h = __atomic_load_n(&shm->active_height, __ATOMIC_ACQUIRE);
                for (uint32_t mi = 0; mi < shm->num_modes && mi < VCAM_MAX_MODES; mi++) {
                    if (cur_fbit != 0 && (shm->modes[mi].format_mask & cur_fbit) == 0) continue;
                    if (shm->modes[mi].width == cur_w && shm->modes[mi].height == cur_h) {
                        for (uint32_t fi = 0; fi < shm->modes[mi].num_fps && fi < VCAM_MAX_FPS; fi++) {
                            uint32_t f = shm->modes[mi].fps[fi];
                            if (f == 0) continue;
                            int32_t f_max = ((int32_t)(1000000u / f) - 3000) / 100;
                            if (f_max >= snapped && f > best_fps) {
                                best_fps = f;
                            }
                        }
                        break;
                    }
                }
                if (best_fps > 0) {
                    if (best_fps != cur_fps) {
                        struct vcam_ipc_req ireq;
                        struct vcam_ipc_resp iresp;
                        memset(&ireq, 0, sizeof(ireq));
                        ireq.magic = VCAM_IPC_MAGIC;
                        ireq.op = VCAM_IPC_SET_FPS;
                        ireq.fps = best_fps;
                        send_ipc_request(shm, &ireq, &iresp);
                    }
                } else if (snapped > max_exp) {
                    snapped = max_exp;
                }
            } else if (snapped > max_exp) {
                snapped = max_exp;
            }
        }
        if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE) {
            struct vcam_ctrl_entry *fa = find_ctrl(shm, V4L2_CID_FOCUS_AUTO);
            if (fa) __atomic_store_n(&fa->cur_val, 0, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&c->cur_val, snapped, __ATOMIC_RELEASE);
        __atomic_fetch_add(&shm->ctrl_seq, 1, __ATOMIC_RELEASE);
        ctrl->value = snapped;
        return 0;
    }

    case VIDIOC_G_EXT_CTRLS: {
        struct v4l2_ext_controls *ecs = (struct v4l2_ext_controls *)arg;
        if (!ecs) { errno = EFAULT; return -1; }
        if (ecs->count == 0) return 0;
        if (!ecs->controls) { errno = EFAULT; return -1; }
        for (uint32_t i = 0; i < ecs->count; i++) {
            struct vcam_ctrl_entry *c = find_ctrl(shm, ecs->controls[i].id);
            if (!c) {
                ecs->error_idx = i;
                errno = EINVAL;
                return -1;
            }
            if (ecs->which == V4L2_CTRL_WHICH_DEF_VAL) {
                ecs->controls[i].value = c->default_value;
            } else if (ecs->which == V4L2_CTRL_WHICH_MIN_VAL) {
                ecs->controls[i].value = c->minimum;
            } else if (ecs->which == V4L2_CTRL_WHICH_MAX_VAL) {
                ecs->controls[i].value = c->maximum;
            } else {
                ecs->controls[i].value =
                    snap_ctrl_val(c, __atomic_load_n(&c->cur_val, __ATOMIC_ACQUIRE));
            }
        }
        return 0;
    }

    case VIDIOC_TRY_EXT_CTRLS:
    case VIDIOC_S_EXT_CTRLS: {
        struct v4l2_ext_controls *ecs = (struct v4l2_ext_controls *)arg;
        if (!ecs) { errno = EFAULT; return -1; }
        if (ecs->count == 0) return 0;
        if (!ecs->controls) { errno = EFAULT; return -1; }
        /* First pass: validate all controls atomically. */
        for (uint32_t i = 0; i < ecs->count; i++) {
            struct vcam_ctrl_entry *c = find_ctrl(shm, ecs->controls[i].id);
            if (!c) {
                ecs->error_idx = i;
                errno = EINVAL;
                return -1;
            }
            int rc = validate_ctrl_val(c, ecs->controls[i].value);
            if (rc < 0) {
                ecs->error_idx = i;
                errno = -rc;
                return -1;
            }
        }
        if (cmd == VIDIOC_S_EXT_CTRLS) {
            bool has_focus_auto = false;
            for (uint32_t i = 0; i < ecs->count; i++) {
                if (ecs->controls[i].id == V4L2_CID_FOCUS_AUTO) {
                    has_focus_auto = true;
                    break;
                }
            }
            for (uint32_t i = 0; i < ecs->count; i++) {
                struct vcam_ctrl_entry *c = find_ctrl(shm, ecs->controls[i].id);
                int32_t snapped = snap_ctrl_val(c, ecs->controls[i].value);
                if (ecs->controls[i].id == V4L2_CID_FOCUS_ABSOLUTE && !has_focus_auto) {
                    struct vcam_ctrl_entry *fa = find_ctrl(shm, V4L2_CID_FOCUS_AUTO);
                    if (fa) __atomic_store_n(&fa->cur_val, 0, __ATOMIC_RELEASE);
                }
                if (ecs->controls[i].id == V4L2_CID_EXPOSURE_ABSOLUTE) {
                    uint32_t cur_fps = __atomic_load_n(&shm->active_fps, __ATOMIC_ACQUIRE);
                    if (cur_fps == 0) cur_fps = 30;
                    int32_t max_exp = ((int32_t)(1000000u / cur_fps) - 3000) / 100;
                    if (max_exp < 3) max_exp = 3;
                    struct vcam_ctrl_entry *dyn = find_ctrl(shm, V4L2_CID_EXPOSURE_AUTO_PRIORITY);
                    int dyn_on = dyn ? __atomic_load_n(&dyn->cur_val, __ATOMIC_ACQUIRE) : 1;
                    if (dyn_on != 0) {
                        uint32_t best_fps = 0;
                        uint32_t cur_fmt = __atomic_load_n(&shm->active_pixfmt, __ATOMIC_ACQUIRE);
                        uint32_t cur_fbit = pixfmt_to_bit(cur_fmt);
                        uint32_t cur_w = __atomic_load_n(&shm->active_width, __ATOMIC_ACQUIRE);
                        uint32_t cur_h = __atomic_load_n(&shm->active_height, __ATOMIC_ACQUIRE);
                        for (uint32_t mi = 0; mi < shm->num_modes && mi < VCAM_MAX_MODES; mi++) {
                            if (cur_fbit != 0 && (shm->modes[mi].format_mask & cur_fbit) == 0) continue;
                            if (shm->modes[mi].width == cur_w && shm->modes[mi].height == cur_h) {
                                for (uint32_t fi = 0; fi < shm->modes[mi].num_fps && fi < VCAM_MAX_FPS; fi++) {
                                    uint32_t f = shm->modes[mi].fps[fi];
                                    if (f == 0) continue;
                                    int32_t f_max = ((int32_t)(1000000u / f) - 3000) / 100;
                                    if (f_max >= snapped && f > best_fps) {
                                        best_fps = f;
                                    }
                                }
                                break;
                            }
                        }
                        if (best_fps > 0) {
                            if (best_fps != cur_fps) {
                                struct vcam_ipc_req ireq;
                                struct vcam_ipc_resp iresp;
                                memset(&ireq, 0, sizeof(ireq));
                                ireq.magic = VCAM_IPC_MAGIC;
                                ireq.op = VCAM_IPC_SET_FPS;
                                ireq.fps = best_fps;
                                send_ipc_request(shm, &ireq, &iresp);
                            }
                        } else if (snapped > max_exp) {
                            snapped = max_exp;
                        }
                    } else if (snapped > max_exp) {
                        snapped = max_exp;
                    }
                }
                __atomic_store_n(&c->cur_val, snapped, __ATOMIC_RELEASE);
                ecs->controls[i].value = snapped;
            }
            __atomic_fetch_add(&shm->ctrl_seq, 1, __ATOMIC_RELEASE);
        }
        return 0;
    }

    case VIDIOC_DQBUF:
    case VIDIOC_QUERYBUF: {
        int rc = real_ioctl(fd, req, arg);
        if (rc == 0 && arg != NULL) {
            struct v4l2_buffer *b = (struct v4l2_buffer *)arg;
            if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
                b->flags &= ~V4L2_BUF_FLAG_TIMESTAMP_MASK;
                b->flags |= V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
                b->flags &= ~V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
                b->flags |= V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
            }
        }
        return rc;
    }

    case VIDIOC_REQBUFS:
    case VIDIOC_STREAMON: {
        int krc = -1;
        for (int attempt = 0; attempt < 12; attempt++) {
            krc = real_ioctl(fd, req, arg);
            if (krc == 0 || (errno != EBUSY && errno != EAGAIN && errno != EINVAL)) break;
            usleep(2000);
        }
        return krc;
    }

    default:
        return real_ioctl(fd, req, arg);
    }
}

/* ==================== Interposed libc symbols ==================== */

int open(const char *pathname, int flags, ...) {
    resolve_syms();
    mode_t mode = 0;
    if (flags & (O_CREAT | O_TMPFILE)) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    if (is_bypassed()) {
        return (flags & (O_CREAT | O_TMPFILE))
            ? real_open(pathname, flags, mode)
            : real_open(pathname, flags);
    }
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return real_open(alt, flags, mode);
    }
    int fd = (flags & (O_CREAT | O_TMPFILE))
        ? real_open(pathname, flags, mode)
        : real_open(pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

int open64(const char *pathname, int flags, ...) {
    resolve_syms();
    mode_t mode = 0;
    if (flags & (O_CREAT | O_TMPFILE)) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    fn_open_t fn = real_open64 ? real_open64 : real_open;
    if (is_bypassed()) {
        return (flags & (O_CREAT | O_TMPFILE))
            ? fn(pathname, flags, mode)
            : fn(pathname, flags);
    }
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return fn(alt, flags, mode);
    }
    int fd = (flags & (O_CREAT | O_TMPFILE))
        ? fn(pathname, flags, mode)
        : fn(pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

int __open_2(const char *pathname, int flags) {
    resolve_syms();
    if (is_bypassed()) return real_open_2(pathname, flags);
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return real_open_2(alt, flags);
    }
    int fd = real_open_2(pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

int __open64_2(const char *pathname, int flags) {
    resolve_syms();
    fn_open2_t fn = real_open64_2 ? real_open64_2 : real_open_2;
    if (is_bypassed()) return fn(pathname, flags);
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return fn(alt, flags);
    }
    int fd = fn(pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

int openat(int dirfd, const char *pathname, int flags, ...) {
    resolve_syms();
    mode_t mode = 0;
    if (flags & (O_CREAT | O_TMPFILE)) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    if (is_bypassed()) {
        return (flags & (O_CREAT | O_TMPFILE))
            ? real_openat(dirfd, pathname, flags, mode)
            : real_openat(dirfd, pathname, flags);
    }
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return real_openat(dirfd, alt, flags, mode);
    }
    int fd = (flags & (O_CREAT | O_TMPFILE))
        ? real_openat(dirfd, pathname, flags, mode)
        : real_openat(dirfd, pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

int openat64(int dirfd, const char *pathname, int flags, ...) {
    resolve_syms();
    mode_t mode = 0;
    if (flags & (O_CREAT | O_TMPFILE)) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    fn_openat_t fn = real_openat64 ? real_openat64 : real_openat;
    if (is_bypassed()) {
        return (flags & (O_CREAT | O_TMPFILE))
            ? fn(dirfd, pathname, flags, mode)
            : fn(dirfd, pathname, flags);
    }
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return fn(dirfd, alt, flags, mode);
    }
    int fd = (flags & (O_CREAT | O_TMPFILE))
        ? fn(dirfd, pathname, flags, mode)
        : fn(dirfd, pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

int __openat_2(int dirfd, const char *pathname, int flags) {
    resolve_syms();
    if (is_bypassed()) return real_openat_2(dirfd, pathname, flags);
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return real_openat_2(dirfd, alt, flags);
    }
    int fd = real_openat_2(dirfd, pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

int __openat64_2(int dirfd, const char *pathname, int flags) {
    resolve_syms();
    fn_openat2_t fn = real_openat64_2 ? real_openat64_2 : real_openat_2;
    if (is_bypassed()) return fn(dirfd, pathname, flags);
    char alt[512];
    if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
        return fn(dirfd, alt, flags);
    }
    int fd = fn(dirfd, pathname, flags);
    if (fd >= 0 && is_video_dev_path(pathname)) maybe_track_fd(fd, pathname);
    return fd;
}

FILE *fopen(const char *pathname, const char *mode) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_fopen(alt, mode);
        }
    }
    return real_fopen(pathname, mode);
}

FILE *fopen64(const char *pathname, const char *mode) {
    resolve_syms();
    fn_fopen_t fn = real_fopen64 ? real_fopen64 : real_fopen;
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return fn(alt, mode);
        }
    }
    return fn(pathname, mode);
}

int stat(const char *pathname, struct stat *statbuf) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_stat(alt, statbuf);
        }
    }
    return real_stat(pathname, statbuf);
}

int stat64(const char *pathname, struct stat64 *statbuf) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_stat64(alt, statbuf);
        }
    }
    return real_stat64(pathname, statbuf);
}

int lstat(const char *pathname, struct stat *statbuf) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_lstat(alt, statbuf);
        }
    }
    return real_lstat(pathname, statbuf);
}

int lstat64(const char *pathname, struct stat64 *statbuf) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_lstat64(alt, statbuf);
        }
    }
    return real_lstat64(pathname, statbuf);
}

ssize_t readlink(const char *pathname, char *buf, size_t bufsiz) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_readlink(alt, buf, bufsiz);
        }
    }
    return real_readlink(pathname, buf, bufsiz);
}

char *realpath(const char *path, char *resolved_path) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(path, alt, sizeof(alt))) {
            return real_realpath(alt, resolved_path);
        }
    }
    return real_realpath(path, resolved_path);
}

int access(const char *pathname, int mode) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_access(alt, mode);
        }
    }
    return real_access(pathname, mode);
}

int faccessat(int dirfd, const char *pathname, int mode, int flags) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_faccessat(dirfd, alt, mode, flags);
        }
    }
    return real_faccessat(dirfd, pathname, mode, flags);
}

int fstatat(int dirfd, const char *pathname, struct stat *statbuf, int flags) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_fstatat(dirfd, alt, statbuf, flags);
        }
    }
    return real_fstatat(dirfd, pathname, statbuf, flags);
}

int fstatat64(int dirfd, const char *pathname, struct stat64 *statbuf, int flags) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_fstatat64(dirfd, alt, statbuf, flags);
        }
    }
    return real_fstatat64(dirfd, pathname, statbuf, flags);
}

int statx(int dirfd, const char *pathname, int flags, unsigned int mask, struct statx *statxbuf) {
    resolve_syms();
    if (!is_bypassed()) {
        char alt[512];
        if (rewrite_sysfs_path(pathname, alt, sizeof(alt))) {
            return real_statx(dirfd, alt, flags, mask, statxbuf);
        }
    }
    return real_statx(dirfd, pathname, flags, mask, statxbuf);
}

int close(int fd) {
    resolve_syms();
    if (fd >= 0 && fd < TRACKED_FD_MAX) {
        atomic_store_explicit(&fd_changed_mode[fd], 0, memory_order_release);
        atomic_store_explicit(&tracked_fds[fd], FD_UNKNOWN, memory_order_release);
    }
    /* Never tear down & reallocate the OUTPUT stream on capture close(): doing so briefly
     * drops V4L2_CAP_VIDEO_CAPTURE under exclusive_caps=1 during rapid open/close sweeps
     * (causing NotFoundError / NotReadableError). The next reader's VIDIOC_S_FMT switches cleanly. */
    return real_close(fd);
}

int dup(int oldfd) {
    resolve_syms();
    int nfd = real_dup(oldfd);
    if (nfd >= 0 && nfd < TRACKED_FD_MAX && is_tracked(oldfd)) {
        atomic_store_explicit(&tracked_fds[nfd], FD_TARGET, memory_order_release);
    }
    return nfd;
}

int dup2(int oldfd, int newfd) {
    resolve_syms();
    int nfd = real_dup2(oldfd, newfd);
    if (nfd >= 0 && nfd < TRACKED_FD_MAX) {
        atomic_store_explicit(&tracked_fds[nfd], is_tracked(oldfd) ? FD_TARGET : FD_UNKNOWN, memory_order_release);
    }
    return nfd;
}

int dup3(int oldfd, int newfd, int flags) {
    resolve_syms();
    int nfd = real_dup3(oldfd, newfd, flags);
    if (nfd >= 0 && nfd < TRACKED_FD_MAX) {
        atomic_store_explicit(&tracked_fds[nfd], is_tracked(oldfd) ? FD_TARGET : FD_UNKNOWN, memory_order_release);
    }
    return nfd;
}

int fcntl(int fd, int cmd, ...) {
    resolve_syms();
    va_list ap;
    va_start(ap, cmd);
    unsigned long arg = va_arg(ap, unsigned long);
    va_end(ap);
    int rc = real_fcntl(fd, cmd, arg);
    if (rc >= 0 && rc < TRACKED_FD_MAX &&
        (cmd == F_DUPFD || cmd == F_DUPFD_CLOEXEC)) {
        atomic_store_explicit(&tracked_fds[rc], is_tracked(fd) ? FD_TARGET : FD_UNKNOWN, memory_order_release);
    }
    return rc;
}

int fcntl64(int fd, int cmd, ...) {
    resolve_syms();
    va_list ap;
    va_start(ap, cmd);
    unsigned long arg = va_arg(ap, unsigned long);
    va_end(ap);
    fn_fcntl_t fn = real_fcntl64 ? real_fcntl64 : real_fcntl;
    int rc = fn(fd, cmd, arg);
    if (rc >= 0 && rc < TRACKED_FD_MAX &&
        (cmd == F_DUPFD || cmd == F_DUPFD_CLOEXEC)) {
        atomic_store_explicit(&tracked_fds[rc], is_tracked(fd) ? FD_TARGET : FD_UNKNOWN, memory_order_release);
    }
    return rc;
}

int ioctl(int fd, unsigned long request, ...) {
    resolve_syms();
    va_list ap;
    va_start(ap, request);
    void *arg = va_arg(ap, void *);
    va_end(ap);

    uint32_t cmd = (uint32_t)request;
    if (!is_bypassed() && _IOC_TYPE(cmd) == 'V' && is_tracked_for_v4l2(fd)) {
        return handle_v4l2_ioctl(fd, cmd, arg);
    }
    return real_ioctl(fd, request, arg);
}
