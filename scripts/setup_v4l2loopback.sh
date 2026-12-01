#!/usr/bin/env bash
# Phase 1a setup & teardown: v4l2loopback device + udev stable path rule.
# Usage:
#   sudo scripts/setup_v4l2loopback.sh up <profile.json> [video_nr]
#   sudo scripts/setup_v4l2loopback.sh down <profile.json>
set -euo pipefail

ACTION="${1:-}"
PROFILE_JSON="${2:-}"
VIDEO_NR="${3:--1}"

log() { printf '[vcam:loopback] %s\n' "$*" >&2; }
die() { printf '[vcam:loopback] ERROR: %s\n' "$*" >&2; exit 1; }

[[ -n "$ACTION" && -n "$PROFILE_JSON" ]] || die "Usage: $0 {up|down} <profile.json> [video_nr]"
[[ -f "$PROFILE_JSON" ]] || die "Profile not found: $PROFILE_JSON"

# Pure shell/awk/sed JSON field extraction (zero Python dependency).
json_str() {
    local key="$1"
    sed -nE "s/^[[:space:]]*\"${key}\"[[:space:]]*:[[:space:]]*\"([^\"]+)\".*/\1/p" "$PROFILE_JSON" | head -n 1
}

PROFILE_ID="$(json_str id)"
CARD_LABEL="$(json_str display_name)"
[[ -n "$PROFILE_ID" && -n "$CARD_LABEL" ]] || die "Failed to parse id/display_name from $PROFILE_JSON"

UDEV_RULE="/etc/udev/rules.d/99-vcam-${PROFILE_ID}.rules"
MODPROBE_CONF="/etc/modprobe.d/vcam-${PROFILE_ID}.conf"
STABLE_SYMLINK="/dev/v4l/by-id/vcam-${PROFILE_ID}"

find_device_by_label() {
    local name_file dev_dir
    for name_file in /sys/devices/virtual/video4linux/video*/name; do
        [[ -r "$name_file" ]] || continue
        if [[ "$(cat "$name_file")" == "$CARD_LABEL" ]]; then
            dev_dir="${name_file%/name}"
            printf '/dev/%s\n' "${dev_dir##*/}"
            return 0
        fi
    done
    return 1
}

require_root() {
    if [[ "$(id -u)" -ne 0 ]]; then
        die "Privileged setup requires root (run via sudo). Runtime ./vcam up/down does not require root."
    fi
}

do_up() {
    require_root
    command -v modprobe >/dev/null || die "modprobe not found"

    if ! lsmod | awk '{print $1}' | grep -qx v4l2loopback; then
        log "Loading v4l2loopback (card_label='$CARD_LABEL', exclusive_caps=1, max_buffers=8)"
        if [[ "$VIDEO_NR" != "-1" ]]; then
            modprobe v4l2loopback \
                video_nr="$VIDEO_NR" \
                card_label="$CARD_LABEL" \
                exclusive_caps=1 \
                max_buffers=8 \
                max_openers=64
        else
            modprobe v4l2loopback \
                card_label="$CARD_LABEL" \
                exclusive_caps=1 \
                max_buffers=8 \
                max_openers=64
        fi
    fi

    local dev=""
    if dev="$(find_device_by_label)"; then
        log "Existing v4l2loopback device found for '$CARD_LABEL': $dev"
    else
        command -v v4l2loopback-ctl >/dev/null || die "v4l2loopback-ctl not found"
        [[ -c /dev/v4l2loopback ]] || die "/dev/v4l2loopback control device missing"
        log "Creating v4l2loopback node (card_label='$CARD_LABEL', exclusive_caps=1, max_buffers=8)"
        if [[ "$VIDEO_NR" != "-1" ]]; then
            v4l2loopback-ctl add -n "$CARD_LABEL" -x 1 -b 8 -o 64 "$VIDEO_NR" >&2
        else
            v4l2loopback-ctl add -n "$CARD_LABEL" -x 1 -b 8 -o 64 >&2
        fi
        for _ in $(seq 1 20); do
            if dev="$(find_device_by_label)" && [[ -c "$dev" ]]; then
                break
            fi
            sleep 0.1
        done
    fi

    [[ -n "$dev" && -c "$dev" ]] || die "Failed to materialize v4l2loopback device for '$CARD_LABEL'"

    cat > "$UDEV_RULE" <<EOF
# Managed by vcam (${PROFILE_ID}) — stable path and rootless desktop user access
SUBSYSTEM=="video4linux", KERNEL=="video*", ATTR{name}=="${CARD_LABEL}", SYMLINK+="v4l/by-id/vcam-${PROFILE_ID}", GROUP="video", MODE="0660", TAG+="uaccess"
KERNEL=="v4l2loopback", GROUP="video", MODE="0660"
EOF

    cat > "$MODPROBE_CONF" <<EOF
# Managed by vcam (${PROFILE_ID})
options v4l2loopback exclusive_caps=1 max_buffers=8 max_openers=64 card_label="${CARD_LABEL}"
EOF

    if command -v udevadm >/dev/null; then
        udevadm control --reload-rules
        udevadm trigger --subsystem-match=video4linux --action=change
        udevadm settle --timeout=5 || true
    fi

    log "Provisioned device=$dev stable_path=$STABLE_SYMLINK udev_rule=$UDEV_RULE"
    printf '%s\n' "$dev"
}

do_down() {
    require_root
    local dev=""
    if dev="$(find_device_by_label)"; then
        if command -v v4l2loopback-ctl >/dev/null && [[ -c /dev/v4l2loopback ]]; then
            log "Deleting v4l2loopback device $dev ('$CARD_LABEL')"
            v4l2loopback-ctl delete "$dev" >&2 || log "Warning: device $dev busy or static; skipped delete"
        fi
    else
        log "No active v4l2loopback device found for '$CARD_LABEL'"
    fi

    rm -f "$UDEV_RULE" "$MODPROBE_CONF"
    if command -v udevadm >/dev/null; then
        udevadm control --reload-rules || true
        udevadm trigger --subsystem-match=video4linux --action=change || true
    fi
    log "Teardown complete for profile $PROFILE_ID"
}

case "$ACTION" in
    up)   do_up ;;
    down) do_down ;;
    *)    die "Unknown action '$ACTION' (expected up|down)" ;;
esac
