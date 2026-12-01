#!/usr/bin/env bash
# Phase 1b setup & teardown: ConfigFS USB composite gadget (UVC + UAC2) via dummy_hcd.
# Only active when the running kernel exposes dummy_hcd (or another UDC).
# Generates real USB device/string descriptors, UVC uncompressed+MJPEG frame descriptors
# from the device profile JSON, and a paired UAC2 microphone on the same USB bus path.
#
# Usage:
#   sudo scripts/setup_usb_gadget.sh check
#   sudo scripts/setup_usb_gadget.sh up <profile.json>
#   sudo scripts/setup_usb_gadget.sh down <profile.json>
set -euo pipefail

ACTION="${1:-}"
PROFILE_JSON="${2:-}"

log() { printf '[vcam:gadget] %s\n' "$*" >&2; }
die() { printf '[vcam:gadget] ERROR: %s\n' "$*" >&2; exit 1; }

has_dummy_hcd() {
    if [[ -d /sys/module/dummy_hcd ]]; then
        return 0
    fi
    if [[ -d /sys/class/udc ]] && [[ -n "$(ls -A /sys/class/udc 2>/dev/null || true)" ]]; then
        return 0
    fi
    if command -v modinfo >/dev/null && modinfo dummy_hcd >/dev/null 2>&1; then
        return 0
    fi
    return 1
}

if [[ "$ACTION" == "check" ]]; then
    if has_dummy_hcd; then
        log "dummy_hcd / UDC available"
        exit 0
    else
        log "dummy_hcd not exposed by kernel $(uname -r) (Phase 1b skipped)"
        exit 1
    fi
fi

[[ -n "$ACTION" && -n "$PROFILE_JSON" ]] || die "Usage: $0 {check|up|down} <profile.json>"
[[ -f "$PROFILE_JSON" ]] || die "Profile not found: $PROFILE_JSON"

json_str() {
    local key="$1"
    sed -nE "s/^[[:space:]]*\"${key}\"[[:space:]]*:[[:space:]]*\"([^\"]+)\".*/\1/p" "$PROFILE_JSON" | head -n 1
}

json_u64() {
    local key="$1"
    sed -nE "s/^[[:space:]]*\"${key}\"[[:space:]]*:[[:space:]]*([0-9]+).*/\1/p" "$PROFILE_JSON" | head -n 1
}

PROFILE_ID="$(json_str id)"
DISPLAY_NAME="$(json_str display_name)"
VENDOR="$(json_str vendor)"
MODEL="$(json_str model)"
VID="$(json_str vid)"
PID="$(json_str pid)"
SEED="$(json_u64 sensor_seed)"
[[ -n "$PROFILE_ID" && -n "$VID" && -n "$PID" ]] || die "Invalid profile JSON: $PROFILE_JSON"

SERIAL="$(printf '%016X' "${SEED:-1}")"
CONFIGFS_ROOT="/sys/kernel/config/usb_gadget"
GADGET_DIR="${CONFIGFS_ROOT}/vcam_${PROFILE_ID}"

require_root() {
    if [[ "$(id -u)" -ne 0 ]]; then
        die "USB gadget ConfigFS manipulation requires root (sudo)."
    fi
}

# Extract modes as lines of: WIDTH HEIGHT FORMATS_CSV FPS_LIST_SPACE
extract_modes() {
    awk '
    /"modes"[[:space:]]*:/ { in_modes=1; next }
    in_modes && /\]/ && !/\{/ { in_modes=0 }
    in_modes && /"width"/ {
        w=""; h=""; fps=""; fmts="";
        if (match($0, /"width"[[:space:]]*:[[:space:]]*([0-9]+)/, m)) w=m[1];
        if (match($0, /"height"[[:space:]]*:[[:space:]]*([0-9]+)/, m)) h=m[1];
        if (match($0, /"fps"[[:space:]]*:[[:space:]]*\[([^]]+)\]/, m)) {
            fps=m[1]; gsub(/[,[:space:]]+/, " ", fps); gsub(/^ | $/, "", fps);
        }
        if (match($0, /"formats"[[:space:]]*:[[:space:]]*\[([^]]+)\]/, m)) {
            fmts=m[1]; gsub(/["[:space:]]/, "", fmts);
        }
        if (w != "" && h != "" && fps != "") {
            printf "%s %s %s %s\n", w, h, fmts, fps;
        }
    }
    ' "$PROFILE_JSON"
}

add_uvc_frame() {
    local fmt_dir="$1" w="$2" h="$3" bpp="$4"
    shift 4
    local fps_list=("$@")
    local frame_dir="${fmt_dir}/${h}p_${w}x${h}"
    mkdir -p "$frame_dir"
    echo "$w" > "${frame_dir}/wWidth"
    echo "$h" > "${frame_dir}/wHeight"
    echo "$(( w * h * bpp ))" > "${frame_dir}/dwMaxVideoFrameBufferSize"

    local min_fps="${fps_list[${#fps_list[@]}-1]}"
    local max_fps="${fps_list[0]}"
    echo "$(( w * h * bpp * 8 * min_fps ))" > "${frame_dir}/dwMinBitRate"
    echo "$(( w * h * bpp * 8 * max_fps ))" > "${frame_dir}/dwMaxBitRate"
    echo "$(( 10000000 / max_fps ))" > "${frame_dir}/dwDefaultFrameInterval"

    local intervals=""
    local f
    for f in "${fps_list[@]}"; do
        intervals+="$(( 10000000 / f ))"$'\n'
    done
    printf '%s' "$intervals" > "${frame_dir}/dwFrameInterval"
}

do_up() {
    require_root
    has_dummy_hcd || die "Kernel $(uname -r) does not expose dummy_hcd (CONFIG_USB_DUMMY_HCD is not set)."

    modprobe libcomposite
    modprobe dummy_hcd is_super_speed=0 || modprobe dummy_hcd
    modprobe usb_f_uvc
    modprobe usb_f_uac2

    if ! mountpoint -q /sys/kernel/config; then
        mount -t configfs none /sys/kernel/config
    fi
    [[ -d "$CONFIGFS_ROOT" ]] || die "ConfigFS usb_gadget directory missing"

    if [[ -d "$GADGET_DIR" ]]; then
        log "Gadget $GADGET_DIR already exists; tearing down first"
        do_down
    fi

    log "Creating composite UVC+UAC2 gadget $GADGET_DIR (VID=0x$VID PID=0x$PID)"
    mkdir -p "$GADGET_DIR"
    echo "0x${VID}" > "${GADGET_DIR}/idVendor"
    echo "0x${PID}" > "${GADGET_DIR}/idProduct"
    echo "0x0200"   > "${GADGET_DIR}/bcdUSB"
    echo "0x0012"   > "${GADGET_DIR}/bcdDevice"
    # Composite IAD device class (matches real multi-function UVC+UAC webcams)
    echo "0xEF"     > "${GADGET_DIR}/bDeviceClass"
    echo "0x02"     > "${GADGET_DIR}/bDeviceSubClass"
    echo "0x01"     > "${GADGET_DIR}/bDeviceProtocol"

    mkdir -p "${GADGET_DIR}/strings/0x409"
    echo "$VENDOR"       > "${GADGET_DIR}/strings/0x409/manufacturer"
    echo "$MODEL"        > "${GADGET_DIR}/strings/0x409/product"
    echo "$SERIAL"       > "${GADGET_DIR}/strings/0x409/serialnumber"

    mkdir -p "${GADGET_DIR}/configs/c.1/strings/0x409"
    echo "UVC + UAC2 Composite" > "${GADGET_DIR}/configs/c.1/strings/0x409/configuration"
    echo 500 > "${GADGET_DIR}/configs/c.1/MaxPower"

    # --- UVC Video Function ---
    local uvc="${GADGET_DIR}/functions/uvc.usb0"
    mkdir -p "$uvc"
    mkdir -p "${uvc}/control/header/h"
    ln -s "${uvc}/control/header/h" "${uvc}/control/class/fs/h"
    ln -s "${uvc}/control/header/h" "${uvc}/control/class/ss/h"

    mkdir -p "${uvc}/streaming/header/h"
    local has_mjpeg=0 has_yuyv=0
    while read -r w h fmts fps_rest; do
        [[ -n "$w" ]] || continue
        read -r -a fps_arr <<< "$fps_rest"
        if [[ ",$fmts," == *",MJPG,"* ]]; then
            has_mjpeg=1
            mkdir -p "${uvc}/streaming/mjpeg/m"
            add_uvc_frame "${uvc}/streaming/mjpeg/m" "$w" "$h" 2 "${fps_arr[@]}"
        fi
        if [[ ",$fmts," == *",YUYV,"* ]]; then
            has_yuyv=1
            mkdir -p "${uvc}/streaming/uncompressed/u"
            add_uvc_frame "${uvc}/streaming/uncompressed/u" "$w" "$h" 2 "${fps_arr[@]}"
        fi
    done < <(extract_modes)

    [[ "$has_mjpeg" -eq 1 ]] && ln -s "${uvc}/streaming/mjpeg/m" "${uvc}/streaming/header/h/m"
    [[ "$has_yuyv" -eq 1 ]]  && ln -s "${uvc}/streaming/uncompressed/u" "${uvc}/streaming/header/h/u"

    ln -s "${uvc}/streaming/header/h" "${uvc}/streaming/class/fs/h"
    ln -s "${uvc}/streaming/header/h" "${uvc}/streaming/class/hs/h"
    ln -s "${uvc}/streaming/header/h" "${uvc}/streaming/class/ss/h"

    # --- UAC2 Microphone Function (same USB bus path & groupId!) ---
    local uac="${GADGET_DIR}/functions/uac2.usb0"
    mkdir -p "$uac"
    echo 0     > "${uac}/p_chmask"  # capture-only (webcam mic, no speaker)
    echo 3     > "${uac}/c_chmask"  # stereo L+R
    echo 48000 > "${uac}/c_srate"
    echo 2     > "${uac}/c_ssize"   # S16_LE

    ln -s "$uvc" "${GADGET_DIR}/configs/c.1/uvc.usb0"
    ln -s "$uac" "${GADGET_DIR}/configs/c.1/uac2.usb0"

    local udc
    udc="$(ls /sys/class/udc | head -n 1)"
    [[ -n "$udc" ]] || die "No UDC controller found in /sys/class/udc"
    echo "$udc" > "${GADGET_DIR}/UDC"
    log "Bound gadget vcam_${PROFILE_ID} to UDC=${udc}"
}

do_down() {
    require_root
    [[ -d "$GADGET_DIR" ]] || { log "Gadget $GADGET_DIR not present"; return 0; }

    log "Tearing down USB gadget $GADGET_DIR"
    echo "" > "${GADGET_DIR}/UDC" 2>/dev/null || true

    rm -f "${GADGET_DIR}/configs/c.1/uvc.usb0" "${GADGET_DIR}/configs/c.1/uac2.usb0"
    rmdir "${GADGET_DIR}/configs/c.1/strings/0x409" 2>/dev/null || true
    rmdir "${GADGET_DIR}/configs/c.1" 2>/dev/null || true

    local uvc="${GADGET_DIR}/functions/uvc.usb0"
    if [[ -d "$uvc" ]]; then
        rm -f "${uvc}/streaming/class/fs/h" "${uvc}/streaming/class/hs/h" "${uvc}/streaming/class/ss/h"
        rm -f "${uvc}/streaming/header/h/m" "${uvc}/streaming/header/h/u"
        rmdir "${uvc}/streaming/mjpeg/m/"* 2>/dev/null || true
        rmdir "${uvc}/streaming/mjpeg/m" 2>/dev/null || true
        rmdir "${uvc}/streaming/uncompressed/u/"* 2>/dev/null || true
        rmdir "${uvc}/streaming/uncompressed/u" 2>/dev/null || true
        rmdir "${uvc}/streaming/header/h" 2>/dev/null || true
        rm -f "${uvc}/control/class/fs/h" "${uvc}/control/class/ss/h"
        rmdir "${uvc}/control/header/h" 2>/dev/null || true
        rmdir "$uvc" 2>/dev/null || true
    fi

    rmdir "${GADGET_DIR}/functions/uac2.usb0" 2>/dev/null || true
    rmdir "${GADGET_DIR}/strings/0x409" 2>/dev/null || true
    rmdir "$GADGET_DIR" 2>/dev/null || true
    log "USB gadget teardown complete"
}

case "$ACTION" in
    up)   do_up ;;
    down) do_down ;;
    *)    die "Unknown action '$ACTION' (expected check|up|down)" ;;
esac
