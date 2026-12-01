# `vcam` — Linux Virtual Webcam Stack Design & Profile Schema

## 1. Objective & Threat Model

`vcam` is a Linux virtual webcam stack written in Rust (with minimal C11 ABI shims for Linux V4L2 headers) with zero Python on the hot path, zero GUI, zero OBS dependency, and zero root privileges required at runtime after initial one-time device setup.

The goal is browser- and OS-level indistinguishability from a physical USB UVC webcam across five axes:
1. **Device Enumeration**: Standard `uvcvideo` driver metadata, USB `bus_info`, USB `idVendor` / `idProduct` / `manufacturer` / `product` / `serial` / `interface` sysfs attributes (so Chromium emits `"<display_name> (<vid>:<pid>)"`), `exclusive_caps=1` capture-only advertisement when active, and a paired audio input sharing the same `groupId`.
2. **Capability Reporting**: Explicit discrete pixel-format (`MJPG`, `YUYV`), frame-size (`VIDIOC_ENUM_FRAMESIZES`), and frame-interval (`VIDIOC_ENUM_FRAMEINTERVALS`) mode tables sourced from device profiles, with live mode renegotiation on `VIDIOC_S_FMT` / `VIDIOC_S_PARM`.
3. **V4L2 Control Surface**: Every profile control exists as a real V4L2 control (`VIDIOC_QUERYCTRL`, `VIDIOC_QUERY_EXT_CTRL`, `VIDIOC_QUERYMENU`, `VIDIOC_G_CTRL`, `VIDIOC_S_CTRL`, `VIDIOC_G_EXT_CTRLS`, `VIDIOC_S_EXT_CTRLS`, `VIDIOC_TRY_EXT_CTRLS`) with exact type, min, max, step, default, and menu items, hiding `v4l2loopback` internal controls; every `VIDIOC_S_CTRL` / `VIDIOC_S_EXT_CTRLS` write drives a live render-pipeline parameter.
4. **Frame Pacing**: Strictly driven by `CLOCK_MONOTONIC` (`clock_nanosleep(TIMER_ABSTIME)`) at the negotiated frame rate with `±2%` jitter, `0.3%` dropped-frame probability, and `V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC` buffer timestamps — never coupled to file decode cadence.
5. **Image & Encoder Statistics**: Persistent per-unit fixed-pattern noise (DSNU + PRNU + column bias) seeded from a 64-bit sensor seed and saved to disk; dynamic luma-coupled ISO shot + read noise; black-level pedestal; Brown–Conrady barrel distortion, radial vignette, lateral chromatic aberration, and corner softness; motion-coupled rolling-shutter scanline skew, damped Ornstein–Uhlenbeck handheld micro-jitter, and AE/AF/AWB hunting & settling state machines; MJPEG (zero B-frames, randomized 15–30 keyframe/quant-refresh cadence) and raw packed YUY2.

---

## 2. High-Level Architecture & Module Boundaries

```
                           +---------------------------------------------------+
                           |   Single Entrypoint: ./vcam                       |
                           |   up <profile> | down | setup | teardown | probe  |
                           |   status | env | exec -- <cmd> | capture | psnr   |
                           +-------------------------+-------------------------+
                                                     |
           +-----------------------------------------+----------------------------------------+
           |                                         |                                        |
           v                                         v                                        v
+---------------------+                 +-------------------------+               +-----------------------+
| Phase 1: Device     |                 | Phase 2: vcamd Pipeline |               | Phase 3: Verification |
| - profile.rs        |                 | 1. source.rs            |               | - tools/probe.html    |
| - device.rs         |                 | 2. sensor.rs            |               | - tools/diff.sh       |
| - setup_v4l2loop.sh |                 | 3. optics.rs            |               | - tools/ident.sh      |
| - setup_usb_gadget  |                 | 4. temporal.rs          |               +-----------------------+
| - PipeWire mic pair |                 | 5. pacer.rs             |
+----------+----------+                 | 6. encoder.rs           |
           |                            | 7. sink.rs + v4l2_br.c  |
           |                            +------------+------------+
           |                                         |
           |                            +------------+------------+
           |                            | Control & State Plane   |
           |                            | - shm.rs (/dev/shm)     |
           |                            | - ipc.rs (ctrl.sock)    |
           |                            | - sysfs materializer    |
           |                            +------------+------------+
           |                                         |
           v                                         v
+---------------------+                 +-------------------------+
| Kernel V4L2 Node    |<==== MMAP ======| Consumers (Chrome,      |
| /dev/videoN         |  OUTPUT->CAP    | Firefox, v4l2-ctl, etc.)|
| (v4l2loopback or    |                 | via libvcam_v4l2.so     |
|  dummy_hcd UVC+UAC) |                 | (shim/vcam_preload.c)   |
+---------------------+                 +-------------------------+
```

### Module Responsibilities & Strict Boundaries

| Module | Path | Responsibility | Owns / Mutates |
|---|---|---|---|
| **CLI & Orchestrator** | `src/main.rs`, `src/cli.rs`, `src/daemon.rs` | Parses CLI commands, launches/stops background daemon, manages PID/runtime state in `$XDG_RUNTIME_DIR/vcam`, hosts probe HTTP server, runs raw capture & PSNR analyzer. All logs go to `stderr`. | Runtime state files, child daemon lifecycle, PipeWire paired mic modules |
| **Profile System** | `src/profile.rs`, `profiles/*.json` | Loads, validates, and resolves device profiles by name or path; validates V4L2 CID ranges/steps/menus and mode tables. | Read-only configuration data |
| **Device Provisioning** | `src/device.rs`, `scripts/setup_v4l2loopback.sh`, `scripts/setup_usb_gadget.sh` | Selects backend (`gadget` if `dummy_hcd` / UDC exposed, otherwise `loopback`). Privileged `setup` creates `v4l2loopback` node (`exclusive_caps=1`, `max_buffers=8`, `card_label`) + `/etc/udev/rules.d/99-vcam.rules` or ConfigFS UVC+UAC2 gadget. Unprivileged `up` locates provisioned or idle writable `exclusive_caps=1` node (never touching in-use nodes) and creates runtime stable symlink + PipeWire paired mic. | Device path discovery, udev/configfs setup scripts, paired PipeWire modules |
| **Shared State & IPC** | `shim/vcam_shm.h`, `src/shm.rs`, `src/ipc.rs` | C-ABI shared memory (`/dev/shm/vcam_shm_v1`) holding active device major/minor, USB identity, discrete mode table, and atomic V4L2 control values; Unix socket (`$XDG_RUNTIME_DIR/vcam/ctrl.sock`) for synchronous mode switches (`SWITCH_MODE`) and control update pings (`CTRL_UPDATE`); materializes virtual USB sysfs tree under `$XDG_RUNTIME_DIR/vcam/sysfs/videoN/`. | `/dev/shm/vcam_shm_v1`, `ctrl.sock`, virtual sysfs dir |
| **V4L2 Hardware Shim** | `shim/vcam_preload.c` -> `lib/libvcam_v4l2.so` | Zero-heap-allocation, seccomp-safe C11 `LD_PRELOAD` interposer for consumer processes. Intercepts ONLY the target `/dev/videoN` capture fds and its `/sys/class/video4linux/videoN` lookups (bypassed when `VCAM_INTERNAL_RAW=1`). Presents UVC capabilities, explicit discrete mode table, full profile V4L2 controls, monotonic timestamp flags, and coordinates live `S_FMT`/`S_PARM` mode switches with `vcamd`. | Consumer fd tracking table, read/write access to SHM control slots |
| **Pipeline Stage 1: Source** | `src/pipeline/source.rs` | Decodes file inputs (`.y4m`/`.raw` natively in Rust; `.mp4`/`.mkv`/`.mov`/`.webm` via background packet-looped `ffmpeg` raw decode into a prefetch ring buffer without re-encoding) or live V4L2 capture (`/dev/videoX`) at profile `native_mode`. Advances source frames strictly by elapsed `CLOCK_MONOTONIC` time, looping seamlessly with zero gap. | Source decoder thread & frame ring buffer |
| **Pipeline Stage 2: Sensor** | `src/pipeline/sensor.rs` | Generates per-unit FPN (DSNU, PRNU, column ADC bias) deterministically from 64-bit `sensor_seed`, persists to `var/sensors/<id>_<seed>_<w>x<h>.fpn`, reloads on subsequent runs. Computes luma-coupled simulated ISO, injects live per-frame Poisson-Gaussian shot + read noise, applies black-level pedestal. | On-disk `.fpn` cache, live per-frame RNG |
| **Pipeline Stage 3: Optics** | `src/pipeline/optics.rs` | Precomputes fixed-point radial warp & gain LUTs from profile magnitudes: Brown–Conrady barrel distortion, lateral chromatic aberration (per-channel R/B radial magnification), sensor-overscan PTZ (`zoom`/`pan`/`tilt`), `cos^4` radial vignette, and O(1) separable blur supporting radial corner softness, AF/manual focus blur, and unsharp-mask `sharpness`. | Precomputed LUTs (rebuilt on mode switch), scratch frame buffers |
| **Pipeline Stage 4: Temporal** | `src/pipeline/temporal.rs` | Estimates scene motion velocity, integrates 2D damped Ornstein–Uhlenbeck handheld micro-jitter, computes per-scanline rolling-shutter skew `(dx[y], dy[y])`, runs AE / AF / AWB hunting & settling state machines on scene/illuminant changes, applies manual overrides and ISP controls (`brightness`, `contrast`, `saturation`, `backlight_compensation`, `power_line_frequency`, `gain`). | 3A state machines, jitter integrator, previous-frame motion proxy |
| **Pipeline Stage 5: Pacer** | `src/pipeline/pacer.rs` | Drives output loop from `CLOCK_MONOTONIC` via `clock_nanosleep(TIMER_ABSTIME)` at active mode `fps` with `±2%` jitter and `0.3%` frame-drop probability; produces monotonic `timeval` timestamps for `v4l2_buffer`. | Monotonic deadline schedule & jitter RNG |
| **Pipeline Stage 6: Encoder** | `src/pipeline/encoder.rs` | Encodes processed RGB frame to `MJPEG` (Baseline DCT, zero B-frames, randomized `15..=30` keyframe/quant-refresh interval setting `V4L2_BUF_FLAG_KEYFRAME`) or packed `YUY2` (`YUYV` 4:2:2 with 2-tap chroma filtering). | Reusable encoded frame buffer, randomized keyframe counter |
| **Pipeline Stage 7: Sink** | `src/pipeline/sink.rs`, `src/v4l2_bridge.c` | Opens V4L2 `OUTPUT` node (`O_RDWR \| O_NONBLOCK`), configures `S_FMT`/`S_PARM`/`REQBUFS`/`MMAP`/`STREAMON`, writes encoded frames via `QBUF` + `poll(POLLOUT)` + non-blocking `DQBUF` honoring backpressure, and performs atomic `STREAMOFF`->reconfigure->`STREAMON` on live mode switch. | Kernel V4L2 output fd and `mmap` buffer pool |
| **Verification Harness** | `tools/probe.html`, `tools/diff.sh`, `tools/ident.sh` | Independent browser & OS verification suite validating enumeration, mode tables, per-control `applyConstraints` + pixel delta, `requestVideoFrameCallback` variance, WebRTC `getStats()`, and multi-run PSNR. | Temporary test captures only |

---

## 3. Device Provisioning: Phase 1a vs Phase 1b

Both paths sit behind `./vcam setup <profile> [--backend auto|loopback|gadget]` and `./vcam teardown [profile]`:

- **Phase 1a (`v4l2loopback`)**: Selected automatically when `dummy_hcd` is not available in the running kernel (e.g., standard desktop kernels where `CONFIG_USB_DUMMY_HCD is not set`).
  - `scripts/setup_v4l2loopback.sh` loads/provisions `v4l2loopback` with configurable `card_label` (profile `display_name`), `exclusive_caps=1`, `max_buffers=8`, `max_openers=64`, and writes `/etc/udev/rules.d/99-vcam.rules` creating a stable path `/dev/v4l/by-id/vcam-<id>` with `GROUP="video", MODE="0660", TAG+="uaccess"`.
  - At runtime (`./vcam up <profile>`, zero root), `vcamd` binds to the provisioned node (or auto-discovers an idle, writable `exclusive_caps=1` `v4l2loopback` node if setup was pre-provisioned), exposes the full profile hardware personality via `libvcam_v4l2.so` + `/dev/shm/vcam_shm_v1` + virtual sysfs, and pairs a PipeWire/PulseAudio virtual microphone with matching `VID:PID` and product description so browsers group audio & video under one `groupId`.
- **Phase 1b (`dummy_hcd` + ConfigFS USB Gadget)**: Selected automatically when `modprobe -n dummy_hcd` succeeds or `/sys/class/udc` exposes a UDC.
  - `scripts/setup_usb_gadget.sh` instantiates `/sys/kernel/config/usb_gadget/vcam_<id>` with real USB Device/IAD descriptors (`idVendor`, `idProduct`, `manufacturer`, `product`, `serialnumber` derived from `sensor_seed`), `functions/uvc.usb0` (Camera Terminal, Processing Unit, Uncompressed YUY2 + MJPEG streaming format/frame/interval descriptors compiled directly from `profile.modes[]`), and `functions/uac2.usb0` (microphone on the same USB configuration/bus path). Teardown unbinds `UDC` and removes the gadget tree cleanly in reverse order.

---

## 4. Profile JSON Schema (`profiles/<name>.json`)

Every device profile is a standalone JSON document conforming to the following schema:

```json
{
  "id": "string (slug, e.g. 'logitech_c920')",
  "display_name": "string (<= 31 ASCII bytes, V4L2 card_label & USB product interface)",
  "vendor": "string (USB iManufacturer, e.g. 'Logitech, Inc.')",
  "model": "string (USB iProduct, e.g. 'HD Pro Webcam C920')",
  "vid": "string (4 lowercase hex digits, e.g. '046d')",
  "pid": "string (4 lowercase hex digits, e.g. '082d')",
  "bus_info": "string (V4L2 bus_info, e.g. 'usb-0000:00:14.0-4')",
  "sensor_seed": "u64 (persistent 64-bit hardware unit seed for FPN & serial)",
  "native_mode": {
    "width": "u32 (native sensor decode width, e.g. 1280)",
    "height": "u32 (native sensor decode height, e.g. 720)",
    "fps": "u32 (native reference fps, e.g. 30)"
  },
  "default_format": "string ('MJPG' | 'YUYV')",
  "modes": [
    {
      "width": "u32",
      "height": "u32",
      "fps": ["u32 (explicit discrete frame rates, descending)"],
      "formats": ["string ('MJPG' | 'YUYV')"]
    }
  ],
  "controls": [
    {
      "key": "string (canonical parameter key, e.g. 'brightness')",
      "cid": "u32 (Linux V4L2_CID_* numeric value, e.g. 9963776 / 0x00980900)",
      "name": "string (<= 31 ASCII bytes, exact uvcvideo control label)",
      "type": "string ('integer' | 'boolean' | 'menu')",
      "min": "i32",
      "max": "i32",
      "step": "i32 (>= 1)",
      "default": "i32 (min <= default <= max)",
      "menu_items": [
        { "index": "u32", "label": "string (<= 31 ASCII bytes)" }
      ]
    }
  ],
  "sensor": {
    "dsnu_sigma": "f32 (fixed-pattern dark offset stddev in [0..1] scale, e.g. 0.0028)",
    "prnu_sigma": "f32 (fixed-pattern pixel gain stddev, e.g. 0.0055)",
    "col_fpn_sigma": "f32 (column ADC bias stddev, e.g. 0.0014)",
    "iso_base": "f32 (base ISO at reference luma, e.g. 100.0)",
    "iso_max": "f32 (maximum auto ISO in low light, e.g. 3200.0)",
    "luma_ref": "f32 (reference mean linear luma for base ISO, e.g. 0.42)",
    "shot_noise_k": "f32 (Poisson photon shot-noise scale at ISO 100, e.g. 0.00018)",
    "read_noise_k": "f32 (Gaussian read-noise stddev at ISO 100, e.g. 0.0032)",
    "black_pedestal": "f32 (black-level floor in [0..1] scale, e.g. 0.012)"
  },
  "optics": {
    "barrel_k1": "f32 (primary Brown-Conrady radial distortion coefficient, e.g. -0.065)",
    "barrel_k2": "f32 (secondary radial distortion coefficient, e.g. 0.012)",
    "vignette_strength": "f32 (quadratic radial falloff at corner r=1, e.g. 0.22)",
    "vignette_fourth": "f32 (quartic radial falloff, e.g. 0.06)",
    "lca_red": "f32 (red channel radial scale delta at r=1, e.g. 0.0035)",
    "lca_blue": "f32 (blue channel radial scale delta at r=1, e.g. -0.0040)",
    "corner_softness": "f32 (max corner PSF blur blend in [0..1], e.g. 0.45)",
    "overscan_margin": "f32 (fractional sensor overscan for EIS/PTZ, e.g. 0.08)"
  },
  "temporal": {
    "rolling_shutter_readout": "f32 (frame-time readout fraction in [0..0.95], e.g. 0.72)",
    "rolling_shutter_gain": "f32 (pixel skew gain per motion unit, e.g. 1.0)",
    "jitter_sigma": "f32 (handheld micro-jitter driving noise px/s^1.5, e.g. 1.4)",
    "jitter_stiffness": "f32 (spring return constant, e.g. 6.0)",
    "jitter_damping": "f32 (velocity damping constant, e.g. 4.2)",
    "ae_target_luma": "f32 (auto-exposure target luma in [0..1], e.g. 0.46)",
    "ae_overshoot": "f32 (underdamped AE hunt overshoot factor, e.g. 0.22)",
    "af_optimal_focus": "i32 (in-focus lens position in control units, e.g. 60)",
    "af_hunt_amplitude": "f32 (initial AF sweep amplitude in control units, e.g. 48.0)",
    "awb_ref_temp_k": "f32 (neutral reference color temperature K, e.g. 4200.0)",
    "scene_change_luma_thresh": "f32 (delta luma triggering 3A hunt, e.g. 0.08)",
    "scene_change_chroma_thresh": "f32 (delta chroma ratio triggering AWB hunt, e.g. 0.05)"
  },
  "pacer": {
    "jitter_fraction": "f32 (max fractional interval jitter, e.g. 0.02 for +-2%)",
    "drop_probability": "f32 (per-frame drop probability, e.g. 0.003 for 0.3%)"
  },
  "encoder": {
    "mjpeg_quality": "u8 (baseline JPEG quality 1..100, e.g. 84)",
    "keyframe_interval_min": "u32 (minimum randomized I-frame/refresh interval, e.g. 15)",
    "keyframe_interval_max": "u32 (maximum randomized I-frame/refresh interval, e.g. 30)"
  }
}
```

### Schema Invariants (Enforced by `src/profile.rs`)
- `display_name.len() <= 31`, `vid.len() == 4` (valid hex), `pid.len() == 4` (valid hex).
- `modes` is non-empty; every `(width, height)` is even and `>= 160x120`; every `fps` is `1..=120`; every `formats` entry is `"MJPG"` or `"YUYV"`.
- `controls` has unique `cid` and unique `key`; for every control `min <= default <= max`, `step >= 1`, and for `menu` controls `menu_items` is non-empty and contains `default`.
- `pacer.jitter_fraction` in `[0.0, 0.15]`, `pacer.drop_probability` in `[0.0, 0.2]`.
- `encoder.keyframe_interval_min <= encoder.keyframe_interval_max` and `>= 1`.

---

## 5. V4L2 Control -> Pipeline Parameter Mapping

| Control Key | V4L2 CID | Web Constraint (Chrome) | Live Pipeline Effect |
|---|---|---|---|
| `brightness` | `0x00980900` | `brightness` | Shifts post-exposure luma offset `((v - def) / 128) * 0.42` |
| `contrast` | `0x00980901` | `contrast` | Scales luma contrast around `0.5` by `pow(2, (v - def) / 85)` |
| `saturation` | `0x00980902` | `saturation` | Scales `(R-Y, B-Y)` chroma gain `(v / def)` (0 = monochrome) |
| `white_balance_automatic` | `0x0098090c` | `whiteBalanceMode` | `1` = AWB hunting/settling state machine; `0` = manual CCT |
| `gain` | `0x00980913` | (V4L2 direct) | Multiplies linear signal gain & scales simulated ISO shot noise |
| `power_line_frequency` | `0x00980918` | (V4L2 direct) | `0/1/2` switches anti-flicker quantization & subtle rolling mains ripple |
| `white_balance_temperature` | `0x0098091a` | `colorTemperature` | Planckian `(R, G, B)` channel gains when manual WB active |
| `sharpness` | `0x0098091b` | `sharpness` | Unsharp-mask detail gain `k * (I - I_blur)` from blur pass |
| `backlight_compensation` | `0x0098091c` | (V4L2 direct) | Lifts center/shadow AE target by `+0.55 EV` |
| `auto_exposure` | `0x009a0901` | `exposureMode` | `3` = AE hunting/settling state machine; `1` = manual exposure |
| `exposure_time_absolute` | `0x009a0902` | `exposureTime` | Scales linear exposure `sqrt(v / def)` & noise profile in manual AE |
| `exposure_dynamic_framerate` | `0x009a0903` | (V4L2 direct) | Allows pacer rate droop in very dark low-light scenes |
| `pan_absolute` | `0x009a0908` | `pan` | Shifts sampling viewport horizontally across overscan + zoom crop |
| `tilt_absolute` | `0x009a0909` | `tilt` | Shifts sampling viewport vertically across overscan + zoom crop |
| `focus_absolute` | `0x009a090a` | `focusDistance` | Defocus blur radius `k * |v - af_optimal_focus|` in manual AF |
| `focus_automatic_continuous` | `0x009a090c` | `focusMode` | `1` = hill-climbing AF hunt & settle; `0` = manual `focus_absolute` |
| `zoom_absolute` | `0x009a090d` | `zoom` | Scales viewport zoom `v / 100.0` (`1.0x .. 5.0x`) |

---

## 6. Runtime Hygiene & Constraints

- **No root at runtime**: All runtime state lives in `$XDG_RUNTIME_DIR/vcam/` (fallback `/tmp/vcam-$UID/`), SHM in `/dev/shm/vcam_shm_v1`, and persistent FPN fields in `var/sensors/`.
- **Single entrypoint**: `./vcam up <profile>` / `./vcam down`.
- **Logging**: Structured timestamped logs exclusively to `stderr` (`stdout` reserved for machine-readable command outputs like `env`, `status`, `psnr`, `probe`).
- **Clean teardown**: `./vcam down` sends `SIGTERM` to `vcamd`, waits for clean V4L2 `STREAMOFF` + buffer release, unloads only the PipeWire virtual mic module IDs recorded in `state.json`, and removes SHM, socket, and virtual sysfs files.
