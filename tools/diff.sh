#!/usr/bin/env bash
# Phase 3 Verification: Run two independent executions of identical source & profile,
# capture frames from each run, and report per-frame PSNR (both cross-run and
# intra-run consecutive frames). Fails if any consecutive or cross-run pair is identical.
#
# Usage:
#   tools/diff.sh [profile] [source_file] [frames] [width] [height]
set -euo pipefail

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
REPO_ROOT="$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)"
VCAM="$REPO_ROOT/vcam"

PROFILE="${1:-c505e_hd_webcam}"
SOURCE="${2:-}"
FRAMES="${3:-45}"
WIDTH="${4:-640}"
HEIGHT="${5:-480}"

if [[ -z "$SOURCE" ]]; then
    if [[ -f /home/user/cam-test.mp4 ]]; then
        SOURCE="/home/user/cam-test.mp4"
    else
        SOURCE="synthetic://office"
    fi
fi

TMP_DIR="$(mktemp -d /tmp/vcam-diff.XXXXXX)"
cleanup() {
    "$VCAM" down >/dev/null 2>&1 || true
    rm -rf "$TMP_DIR"
}
trap cleanup EXIT

run_once() {
    local run_name="$1"
    local out_raw="$2"
    printf '[diff.sh] === %s: profile=%s source=%s ===\n' "$run_name" "$PROFILE" "$SOURCE" >&2
    "$VCAM" up "$PROFILE" --source "$SOURCE" --no-mic
    sleep 0.4
    local dev
    dev="$("$VCAM" status | sed -nE 's/^[[:space:]]*"dev_path"[[:space:]]*:[[:space:]]*"([^"]+)".*/\1/p' | head -n 1)"
    [[ -n "$dev" ]] || { printf '[diff.sh] ERROR: could not determine device path\n' >&2; exit 1; }
    "$VCAM" exec -- "$VCAM" capture "$dev" "$out_raw" "$FRAMES" "$WIDTH" "$HEIGHT" MJPG
    "$VCAM" down
    sleep 0.3
}

run_once "Run 1" "$TMP_DIR/run1.raw"
run_once "Run 2" "$TMP_DIR/run2.raw"

printf '[diff.sh] Computing per-frame PSNR (%sx%s, %s frames)...\n' "$WIDTH" "$HEIGHT" "$FRAMES" >&2
"$VCAM" psnr "$TMP_DIR/run1.raw" "$TMP_DIR/run2.raw" "$WIDTH" "$HEIGHT"
