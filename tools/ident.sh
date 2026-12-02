#!/usr/bin/env bash
# Phase 3 Verification: Print what both the OS (V4L2, sysfs, udev, PipeWire)
# and a real browser (Google Chrome) report about the active virtual camera.
#
# Usage:
#   tools/ident.sh [profile]
set -euo pipefail

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
REPO_ROOT="$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)"
VCAM="$REPO_ROOT/vcam"
PROFILE="${1:-c505e_hd_webcam}"

STARTED_HERE=0
cleanup() {
    if [[ "$STARTED_HERE" -eq 1 ]]; then
        "$VCAM" down >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT

if ! "$VCAM" status >/dev/null 2>&1; then
    printf '[ident.sh] vcam not active; starting profile %s...\n' "$PROFILE" >&2
    "$VCAM" up "$PROFILE"
    STARTED_HERE=1
    sleep 0.4
fi

STATUS_JSON="$("$VCAM" status)"
DEV_PATH="$(printf '%s\n' "$STATUS_JSON" | sed -nE 's/^[[:space:]]*"dev_path"[[:space:]]*:[[:space:]]*"([^"]+)".*/\1/p' | head -n 1)"
STABLE_PATH="$(printf '%s\n' "$STATUS_JSON" | sed -nE 's/^[[:space:]]*"stable_path"[[:space:]]*:[[:space:]]*"([^"]+)".*/\1/p' | head -n 1)"
VIDEO_NR="$(printf '%s\n' "$STATUS_JSON" | sed -nE 's/^[[:space:]]*"video_nr"[[:space:]]*:[[:space:]]*([0-9]+).*/\1/p' | head -n 1)"

printf '==================================================================\n'
printf '1. OS REPORT (V4L2 + SYSFS + AUDIO)\n'
printf '==================================================================\n'
printf 'Device Node : %s\n' "$DEV_PATH"
printf 'Stable Path : %s\n' "$STABLE_PATH"
printf '\n--- Virtualized USB Sysfs (/sys/class/video4linux/video%s) ---\n' "$VIDEO_NR"
"$VCAM" exec -- sh -c "
  d='/sys/class/video4linux/video${VIDEO_NR}'
  printf 'name         : %s\n' \"\$(cat \"\$d/name\" 2>/dev/null || echo N/A)\"
  printf 'idVendor     : %s\n' \"\$(cat \"\$d/device/../idVendor\" 2>/dev/null || echo N/A)\"
  printf 'idProduct    : %s\n' \"\$(cat \"\$d/device/../idProduct\" 2>/dev/null || echo N/A)\"
  printf 'manufacturer : %s\n' \"\$(cat \"\$d/device/../manufacturer\" 2>/dev/null || echo N/A)\"
  printf 'product      : %s\n' \"\$(cat \"\$d/device/../product\" 2>/dev/null || echo N/A)\"
  printf 'serial       : %s\n' \"\$(cat \"\$d/device/../serial\" 2>/dev/null || echo N/A)\"
  printf 'interface    : %s\n' \"\$(cat \"\$d/device/interface\" 2>/dev/null || echo N/A)\"
"

printf '\n--- v4l2-ctl --info ---\n'
"$VCAM" exec -- v4l2-ctl -d "$DEV_PATH" --info

printf '\n--- v4l2-ctl --list-formats-ext ---\n'
"$VCAM" exec -- v4l2-ctl -d "$DEV_PATH" --list-formats-ext

printf '\n--- v4l2-ctl --list-ctrls-menus ---\n'
"$VCAM" exec -- v4l2-ctl -d "$DEV_PATH" --list-ctrls-menus

if command -v pactl >/dev/null && pactl info >/dev/null 2>&1; then
    printf '\n--- Paired PipeWire Audio Source ---\n'
    pactl list sources | awk '/vcam_audio_mic_/{f=1} f{print} f && /^$/{exit}' || true
fi

printf '\n==================================================================\n'
printf '2. BROWSER REPORT (Google Chrome via tools/probe.html?mode=ident)\n'
printf '==================================================================\n'
"$VCAM" probe --mode ident
