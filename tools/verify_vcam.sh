#!/usr/bin/env bash
set -euo pipefail

VCAM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SO_PATH="${VCAM_ROOT}/lib/libvcam_v4l2.so"
STATE_FILE="${XDG_RUNTIME_DIR:-/tmp/vcam-$(id -u)}/vcam/state.json"

DEV="${1:-}"
if [[ -z "$DEV" && -f "$STATE_FILE" ]]; then
    DEV="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["dev_path"])' "$STATE_FILE" 2>/dev/null || true)"
fi
if [[ -z "$DEV" ]]; then
    echo "Usage: $0 [/dev/videoN] [real_ladder.txt]" >&2
    exit 1
fi
REAL_LADDER="${2:-}"

echo "=== Verifying $DEV via $SO_PATH ==="
echo "--- F1: Discrete formats & intervals ---"
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --list-formats-ext | tee /tmp/vcam_ladder.txt

PROF_ID=""
if [[ -f "$STATE_FILE" ]]; then
    PROF_ID="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1])).get("profile_id",""))' "$STATE_FILE" 2>/dev/null || true)"
fi
DEFAULT_DUMP="${VCAM_ROOT}/profiles/${PROF_ID:-c505e_hd_webcam}_real_v4l2.txt"
REAL_DUMP="${REAL_LADDER:-$DEFAULT_DUMP}"
if [[ -f "$REAL_DUMP" ]]; then
    echo "--- F9a: Verbatim 176x144 presence check in $REAL_DUMP ---"
    grep -n "Size: Discrete 176x144" "$REAL_DUMP"
    echo "--- F9b: Direct mode-set audit against verbatim hardware dump ($REAL_DUMP) ---"
    python3 - "$REAL_DUMP" /tmp/vcam_ladder.txt <<'PY'
import re, sys

def parse_dump(path):
    modes = {"YUYV": {}, "H264": {}, "MJPG": {}}
    cur_fmt, cur_sz = None, None
    for line in open(path):
        if line.startswith("#"):
            continue
        m_f = re.search(r"(?:Pixel Format:\s+'(\w+)'|\[\d+\]:\s+'(\w+)')", line)
        if m_f:
            cur_fmt = m_f.group(1) or m_f.group(2)
            cur_sz = None
            continue
        m_s = re.search(r"Size:\s+Discrete\s+(\d+)x(\d+)", line)
        if m_s and cur_fmt in modes:
            cur_sz = (int(m_s.group(1)), int(m_s.group(2)))
            modes[cur_fmt].setdefault(cur_sz, [])
            continue
        m_i = re.search(r"Interval:\s+Discrete\s+[0-9.]+\s*s\s*\(([0-9.]+)\s*fps\)", line)
        if m_i and cur_fmt in modes and cur_sz:
            modes[cur_fmt][cur_sz].append(float(m_i.group(1)))
    return modes

hw = parse_dump(sys.argv[1])
vc = parse_dump(sys.argv[2])

invented = []
for fmt in ("MJPG", "YUYV"):
    for sz, rates in vc[fmt].items():
        hw_rates = hw[fmt].get(sz, [])
        for r in rates:
            if r not in hw_rates:
                invented.append((fmt, sz, r))

missing_in_r1_band = []
trimmed_by_r1 = []
for fmt in ("MJPG", "YUYV"):
    for (w, h), rates in hw[fmt].items():
        ar = w / h
        for r in rates:
            in_r1 = (w >= 320 and h >= 240 and r >= 15.0 and 1.2222 <= ar <= 1.7778)
            present = r in vc[fmt].get((w, h), [])
            if in_r1 and not present:
                missing_in_r1_band.append((fmt, (w, h), r))
            elif not in_r1 and not present:
                trimmed_by_r1.append((fmt, f"{w}x{h}@{r:g}"))

print(f"Invented modes not in C920 hardware dump: {len(invented)}")
print(f"Missing C920 modes inside R1 band (>=320x240, >=15fps, <=16:9): {len(missing_in_r1_band)}")
print(f"Hardware rows intentionally trimmed by R1 floor/aspect/H264: {len(trimmed_by_r1)} (includes 160x90, 160x120, 176x144, 320x180, >16:9 padded sizes, and <15fps rates)")
if invented or missing_in_r1_band:
    print("INVENTED:", invented)
    print("MISSING:", missing_in_r1_band)
    sys.exit(1)
PY
fi

echo "--- F2: Fresh-start control values ---"
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" \
    --get-ctrl=sharpness,white_balance_automatic,white_balance_temperature,auto_exposure,exposure_time_absolute,exposure_dynamic_framerate,focus_automatic_continuous,focus_absolute

echo "--- F3: Exposure 900 at current fps (must clamp <=303 at 30fps or drop fps) ---"
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --set-ctrl=auto_exposure=1
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --set-ctrl=exposure_time_absolute=900
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --get-ctrl=exposure_time_absolute
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --get-parm

echo "--- F3b: Exposure 500 with dynamic_framerate=1 (must drop to 15fps and accept 500) ---"
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --set-ctrl=exposure_time_absolute=500
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --get-ctrl=exposure_time_absolute
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --get-parm

echo "--- F3c: Exposure 100 after 500 (must restore 30fps, no ratchet) ---"
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --set-ctrl=exposure_time_absolute=100
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --get-ctrl=exposure_time_absolute
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --get-parm

echo "--- Restore continuous AE ---"
LD_PRELOAD="$SO_PATH" v4l2-ctl --device="$DEV" --set-ctrl=auto_exposure=3

echo "--- R10: PipeWire sinks & sources matching vcam / C920 ---"
echo "Sinks:"
pactl list sinks short | grep -iE "vcam|c920" || echo "(none - expected)"
echo "Sources:"
pactl list sources short | grep -iE "vcam|c920" || echo "(none - ERROR: mic missing!)"
pactl list sources | awk '/Name: vcam_audio_mic_/{f=1} f{print} f && /device\.product\.name/{f=0}'
