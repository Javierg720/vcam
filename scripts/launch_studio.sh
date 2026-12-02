#!/usr/bin/env bash
# Self-healing desktop application launcher for vcam Studio.
# Ensures vcamd and the local Studio HTTP server are running, restores the last
# selected media source if available, and opens vcam Studio in a standalone app window.
#
# Usage:
#   launch_studio.sh          # Start/connect virtual camera + open vcam Studio window
#   launch_studio.sh --probe  # Open the browser verification probe window
#   launch_studio.sh --stop   # Stop virtual camera daemon & Studio HTTP server
set -euo pipefail

REPO_ROOT="/home/user/vcam"
VCAM="$REPO_ROOT/vcam"
SHIM_SO="$REPO_ROOT/lib/libvcam_v4l2.so"
PROFILE="c505e_hd_webcam"
RT_DIR="${XDG_RUNTIME_DIR:-/tmp/vcam-$(id -u)}/vcam"
UI_PID_FILE="$RT_DIR/ui.pid"
UI_PORT_FILE="$RT_DIR/ui.port"
LAST_SRC_JSON="$REPO_ROOT/var/last_source.json"
CHROME_PROFILE="/home/user/.local/share/vcam-chrome-profile"

mkdir -p "$RT_DIR"

MODE="studio"
case "${1:-}" in
    --probe) MODE="probe" ;;
    --stop)  MODE="stop" ;;
esac

if [[ "$MODE" == "stop" ]]; then
    if [[ -f "$UI_PID_FILE" ]]; then
        UI_PID="$(cat "$UI_PID_FILE" 2>/dev/null || true)"
        [[ -n "$UI_PID" ]] && kill "$UI_PID" 2>/dev/null || true
        rm -f "$UI_PID_FILE" "$UI_PORT_FILE"
    fi
    "$VCAM" down || true
    if command -v notify-send >/dev/null 2>&1; then
        notify-send -a "vcam Studio" -i "$REPO_ROOT/assets/vcam-studio.svg" "vcam Studio" "Virtual camera stopped." || true
    fi
    exit 0
fi

# 1. Ensure vcamd is running; restore last chosen image/video if available
if ! "$VCAM" status >/dev/null 2>&1; then
    "$VCAM" up "$PROFILE"
    if [[ -f "$LAST_SRC_JSON" ]]; then
        LAST_SRC="$(sed -nE 's/^[[:space:]]*"source"[[:space:]]*:[[:space:]]*"([^"]+)".*/\1/p' "$LAST_SRC_JSON" | head -n 1)"
        LAST_FIT="$(sed -nE 's/^[[:space:]]*"fit"[[:space:]]*:[[:space:]]*"([^"]+)".*/\1/p' "$LAST_SRC_JSON" | head -n 1)"
        if [[ -n "$LAST_SRC" && ( "$LAST_SRC" == synthetic://* || -f "$LAST_SRC" ) ]]; then
            "$VCAM" set-source "$LAST_SRC" --fit "${LAST_FIT:-cover}" || true
        fi
    fi
fi

# 2. Ensure vcam Studio HTTP server is running on a local port (8766..8775)
PORT=""
if [[ -f "$UI_PORT_FILE" ]]; then
    CAND="$(cat "$UI_PORT_FILE" 2>/dev/null || true)"
    if [[ -n "$CAND" ]] && curl -sf "http://127.0.0.1:${CAND}/api/state" >/dev/null 2>&1; then
        PORT="$CAND"
    fi
fi

if [[ -z "$PORT" ]]; then
    if curl -sf "http://127.0.0.1:8766/api/state" >/dev/null 2>&1; then
        PORT="8766"
    else
        for p in 8766 8767 8768 8769 8770 8771 8772 8773 8774 8775; do
            if ! ss -tln 2>/dev/null | grep -qE ":${p}\b"; then
                PORT="$p"
                break
            fi
        done
        PORT="${PORT:-8766}"
        setsid bash -c 'echo $$ > "$1"; shift; exec "$@"' _ "$UI_PID_FILE" "$VCAM" ui --port "$PORT" </dev/null >> "$RT_DIR/ui.log" 2>&1 &
        echo "$PORT" > "$UI_PORT_FILE"
        for _ in $(seq 1 30); do
            if curl -sf "http://127.0.0.1:${PORT}/api/state" >/dev/null 2>&1; then
                break
            fi
            sleep 0.1
        done
    fi
fi

URL="http://127.0.0.1:${PORT}/"
if [[ "$MODE" == "probe" ]]; then
    URL="http://127.0.0.1:${PORT}/tools/probe.html"
fi

# 3. Pick Wayland or X11 Chrome ozone flag dynamically
OZONE_ARG=""
if [[ -n "${WAYLAND_DISPLAY:-}" ]]; then
    OZONE_ARG="--ozone-platform=wayland"
fi

CHROME_BIN="/usr/bin/google-chrome"
[[ -x "$CHROME_BIN" ]] || CHROME_BIN="$(command -v chromium || command -v chromium-browser || true)"
[[ -n "$CHROME_BIN" ]] || { echo "No Chrome/Chromium binary found" >&2; exit 1; }

exec env LD_PRELOAD="$SHIM_SO" \
    "$CHROME_BIN" \
    $OZONE_ARG \
    --class=vcam-studio \
    --user-data-dir="$CHROME_PROFILE" \
    --use-fake-ui-for-media-stream \
    --no-first-run \
    --no-default-browser-check \
    --app="$URL"
