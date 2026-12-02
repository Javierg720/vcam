#ifndef VCAM_SHM_H
#define VCAM_SHM_H

#include <stdint.h>

#define VCAM_SHM_MAGIC    0x5643414D53484D31ULL /* "VCAMSHM1" */
#define VCAM_SHM_VERSION  1U
#define VCAM_SHM_PATH     "/dev/shm/vcam_shm_v1"

#define VCAM_MAX_FORMATS     4
#define VCAM_MAX_MODES       32
#define VCAM_MAX_FPS         16
#define VCAM_MAX_CONTROLS    48
#define VCAM_MAX_MENU_ITEMS  8

#define VCAM_FMT_BIT_MJPG  (1U << 0)
#define VCAM_FMT_BIT_YUYV  (1U << 1)

/* IPC opcodes over ctrl.sock */
#define VCAM_IPC_MAGIC        0x56434950U /* "VCIP" */
#define VCAM_IPC_SWITCH_MODE  1U
#define VCAM_IPC_SET_FPS      2U
#define VCAM_IPC_CTRL_UPDATED 3U

struct vcam_menu_item {
    uint32_t index;
    char     label[32];
};

struct vcam_ctrl_entry {
    uint32_t cid;
    uint32_t ctrl_type; /* V4L2_CTRL_TYPE_* */
    char     name[32];
    int32_t  minimum;
    int32_t  maximum;
    int32_t  step;
    int32_t  default_value;
    uint32_t flags;
    uint32_t menu_mask;
    uint32_t num_menu_items;
    uint32_t _pad0;
    struct vcam_menu_item menu_items[VCAM_MAX_MENU_ITEMS];
    int32_t  cur_val; /* Accessed with atomic intrinsics */
    int32_t  _pad1;
};

struct vcam_mode_entry {
    uint32_t width;
    uint32_t height;
    uint32_t format_mask;
    uint32_t num_fps;
    uint32_t fps[VCAM_MAX_FPS];
};

struct vcam_shm {
    uint64_t magic;
    uint32_t version;
    uint32_t active;           /* atomic: 1 = daemon live */
    uint32_t target_dev_major; /* usually 81 */
    uint32_t target_dev_minor;
    int32_t  target_video_nr;  /* e.g. 2 for /dev/video2 */
    uint32_t daemon_pid;

    char     target_dev_path[128];
    char     sysfs_root[256];  /* e.g. /run/user/1000/vcam/sysfs/video2 */
    char     sock_path[256];   /* e.g. /run/user/1000/vcam/ctrl.sock */

    char     driver[16];       /* "uvcvideo" */
    char     card[32];         /* profile display_name */
    char     bus_info[32];     /* profile bus_info */
    uint32_t kernel_version;

    uint32_t active_pixfmt;    /* atomic */
    uint32_t active_width;     /* atomic */
    uint32_t active_height;    /* atomic */
    uint32_t active_fps;       /* atomic */
    uint32_t _pad_hdr;
    uint64_t ctrl_seq;         /* atomic: incremented on every S_CTRL */

    uint32_t num_formats;
    uint32_t formats[VCAM_MAX_FORMATS];
    char     format_descs[VCAM_MAX_FORMATS][32];
    uint32_t format_flags[VCAM_MAX_FORMATS];

    uint32_t num_modes;
    uint32_t _pad_modes;
    struct vcam_mode_entry modes[VCAM_MAX_MODES];

    uint32_t num_controls;
    uint32_t _pad_ctrls;
    struct vcam_ctrl_entry controls[VCAM_MAX_CONTROLS];

    /* Internal Studio framing controls (available even on profiles without UVC PTZ, e.g. C505e) */
    int32_t  studio_pan;   /* atomic: -36000..+36000 */
    int32_t  studio_tilt;  /* atomic: -36000..+36000 */
    int32_t  studio_zoom;  /* atomic: 100..500 */
    int32_t  _pad_ptz;
};

struct vcam_ipc_req {
    uint32_t magic;
    uint32_t op;
    uint32_t pixfmt;
    uint32_t width;
    uint32_t height;
    uint32_t fps;
    uint32_t cid;
    int32_t  val;
};

struct vcam_ipc_resp {
    uint32_t magic;
    int32_t  status; /* 0 = OK, negative = -errno */
    uint32_t pixfmt;
    uint32_t width;
    uint32_t height;
    uint32_t fps;
};

#endif /* VCAM_SHM_H */
