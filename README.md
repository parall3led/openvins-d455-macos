# OpenVINS: ROS-free live VIO on Apple Silicon macOS

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Integration work to run [OpenVINS](https://github.com/rpng/open_vins) — an
MSCKF-based visual-inertial estimator — as a **live, ROS-free pipeline** on
Apple Silicon macOS. Builds on the ROS-free fork by
[zauberflote1](https://github.com/zauberflote1/open_vins), which adds the OVSS
binary sensor-stream protocol and a replay binary. This repo adds the
host-side integration glue: a per-sensor producer against a stereo-inertial
reference rig, a Dockerfile for the Linux container path, and tuning
patches for the initializer and estimator config.

> **Visualize an actual run in the browser:** pipe the TUM output of
> `ov_msckf_replay` through
> [`mavlink-wasm-demo/src/tum_to_mavlink`](https://github.com/parall3led/mavlink-wasm-demo#replay-an-actual-vio-run)
> and drop the resulting `.bin` into the [live demo](https://parall3led.github.io/mavlink-wasm-demo/).

## What's in here

| Path | What |
| --- | --- |
| `d455_ovss_producer/` | **Custom C++ producer** that opens each sensor at the *per-sensor* API (not the bundled pipeline), so IMU stays at its native rate while video streams independently, and writes an OVSS v1 stream to stdout for `ov_msckf_replay`. Buffered gyro samples wait for bracketing accelerometer readings; frame-index snapshot via `fetch_add` avoids a TOCTOU on the preview cadence. |
| `docker/Dockerfile` | Ubuntu 22.04 image that builds `librealsense` + OpenVINS (`ov_msckf_replay`) + the producer, no ROS. Trimmed deps (no `libboost-all-dev`), non-root runtime user, `set -eux` on every `RUN` for honest failure modes. |
| `scripts/apply.sh` | Idempotent one-shot to stage an upstream checkout with patches + producer + Dockerfile applied. |
| `patches/0001-ov_init-*.patch` | Relaxes the dynamic-initializer's minimum valid-feature count for low-texture indoor scenes. |
| `patches/0002-rs_d455-*.patch` | Reference-rig-specific tuning for the estimator config (propagation window, gravity-tilt tolerance, GPU flag). |
| `patches/0003-zstudio-*.patch` | OVSS live preview in the zstudio connection dialog. |
| `NEXT_STEPS.md` | Status notes — what works today, what's still drifting, and the Kalibr-calibration path forward. |

## Why this exists

Two integration problems make running a live, ROS-free VIO pipeline on
Apple Silicon macOS painful:

1. **No host-USB passthrough to Docker on macOS.** Docker Desktop's VM can't
   attach USB, so a Linux VIO container can't see the camera directly — a
   QEMU Ubuntu VM with USB passthrough is the actual working path.
2. **The vendor's pipeline API throttles IMU to the video sync rate.** Under
   QEMU USB passthrough, `pipe.start(cfg, cb)` only fires the motion callback —
   video never arrives. And the sync API (`pipe.wait_for_frames`) does deliver
   video but synchronises IMU down to ~30 Hz, far below what OpenVINS's static
   initializer needs to detect motion.

The fix is a **per-sensor producer**: open video and motion sensors
independently, serve each on its native callback at its native rate, and
emit a single merged OVSS v1 stream to the replay binary.

## How it fits together

```
┌────────────────────────── Apple Silicon Mac ─────────────────────────┐
│                                                                      │
│   camera USB  ───▶  QEMU Ubuntu VM (USB passthrough)                 │
│                       │                                              │
│                       ▼                                              │
│                     d455_ovss_producer  ──stdout OVSS v1──┐          │
│                       │                                   │          │
│                       └──────────────────────────────────▶│          │
│                                                           ▼          │
│                                                   ov_msckf_replay    │
│                                                           │          │
│                                                           ▼          │
│                                                   TUM trajectory     │
└──────────────────────────────────────────────────────────────────────┘
```

## Build

### With Docker (recommended on Linux; works on Mac inside a QEMU Ubuntu VM)

One script stages an upstream `open_vins` checkout, applies all three patches, drops
the producer in under `tools/`, and copies the Dockerfile up to the build root:

```bash
# Clone this repo, then:
./scripts/apply.sh                 # clones zauberflote1/open_vins next door
# or: ./scripts/apply.sh /path/to/existing/open_vins

cd ../open_vins
docker build -t openvins-d455 .
```

`apply.sh` is idempotent — already-applied patches are detected and skipped,
and the script checks all pending patches before applying any. Fresh clones
use OpenVINS revision `420c5657bc104211beaa9c01a94e0fbffd14e0cb`.
Existing checkouts retain their current revision. To check upstream changes,
run `UPSTREAM_REF=HEAD ./scripts/apply.sh "$(mktemp -d)/open_vins"`.

### Native macOS (producer only)

The producer itself builds standalone on macOS against a locally-built
`librealsense` — useful for debugging the stream without launching the VM:

```bash
./scripts/apply.sh ../open_vins
cmake -S d455_ovss_producer -B build \
  -DOV_CORE_INCLUDE="$PWD/../open_vins/ov_core/src" \
  -DREALSENSE_DIR="$HOME/realsense_build/librealsense"
cmake --build build
./build/d455_ovss_producer --no-imu --ir --width 640 --height 480 --fps 30 > stream.ovss
```

## Run

Inside the container (or on a native Linux host with the camera attached):

```bash
d455_ovss_producer | ov_msckf_replay \
    /opt/openvins/config/rs_d455/estimator_config.yaml \
    --tum /tmp/d455_traj.tum
```

The resulting TUM trajectory can be plotted with `evo_traj` or `ov_eval`.

### Exposure-centered IR and stereo

After rebuilding the producer, choose one of these acquisition modes.
Stop with Ctrl-C. The OVSS files contain imagery and motion data.

```sh
d455_ovss_producer --center-ir > left.ovss
d455_ovss_producer --stereo-ir > stereo.ovss
```

Both modes add the signed wrapping D400 sensor-minus-frame metadata
offset (microseconds) to the SDK timestamp once. Missing metadata,
arrival-time stamps, mixed clock domains and nonmonotonic output fail
the capture. Plain `--ir` and default color retain SDK video timestamps.
All modes buffer gyro samples for interpolation between accelerometer
readings. Gaps over 50 ms and samples outside the retained history are
discarded. Shutdown reports dropped and still-pending samples.

Stereo emits left (0) and right (1) together only for identical corrected
timestamps. Frame counts and preview cadence refer to pairs. Check stderr
for unmatched frames. The stock pinned rs_d455 YAML describes **one color
camera**. Before IR replay, supply matching IR intrinsics, camera-to-IMU
timing and transforms, and for stereo set `max_cameras: 2` and
`use_stereo: true`. With IMU enabled, stderr prints factory gyro-to-camera
transforms and intrinsics for comparison. Verify axis conventions and
calibration on the actual rig. The existing guest scripts still use
`--ir` and the installed container image.

Run the hardware-independent checks with
`c++ -std=c++17 tests/test_timing.cpp -o build/test_timing && build/test_timing`
after creating the build directory.

## Current status

The D455 initialized and produced 2,120 poses over 71.14 seconds in the
guided trial. The estimated trajectory diverged during a short handheld
movement. See [trial findings](NEXT_STEPS.md) for measurements and open
questions about visual tracking, synchronization and calibration.

## Reference hardware

The reference rig for this work is an Intel RealSense D455 (BMI085 IMU),
firmware 5.17. Any global-shutter stereo + IMU sensor exposed through the
same vendor SDK should drop in with minimal changes to
`d455_ovss_producer.cpp` (the per-sensor profile search is the only
hardware-specific block).

## License

MIT — see [`LICENSE`](LICENSE). The producer `#include`s headers from
[zauberflote1/open_vins](https://github.com/zauberflote1/open_vins), which is
GPLv3 — the combined binary therefore inherits GPLv3. The sources in this repo
are MIT so they can be reused independently.

## Live preview in zstudio

In the patched studio, choose **Connect → OVSS** and enter the TCP endpoint of
a server that sends an OVSS v1 header to each new client, for example
`tcp://127.0.0.1:9000`. The producer writes binary data to stdout. It needs a
separate TCP relay for this connection. The preview uses the stream's camera
intrinsics and displays incoming frames and IMU samples. Recording is available
with the ROS transports.

## Native checks on macOS

Use a disposable upstream checkout. Staging applies all three patches (including
the zstudio OVSS transport) and replaces the staged Dockerfile and producer sources.
With CMake, Homebrew librealsense, NumPy and PyQt5 installed, run from this repo.

```bash
export UPSTREAM_DIR="$(mktemp -d)/open_vins"
./scripts/apply.sh "$UPSTREAM_DIR"
cmake -S d455_ovss_producer -B build \
  -DOV_CORE_INCLUDE="$UPSTREAM_DIR/ov_core/src" \
  -DCMAKE_PREFIX_PATH="$(brew --prefix librealsense)"
cmake --build build
python3 tests/test_ovss_roundtrip.py
python3 tests/test_ovss_live.py
python3 tests/test_ovss_live.py --tcp
python3 tests/test_ovss_tripod.py
```

The headless suite exercises the receiver and connection dialog. The separate
`--tcp` check opens a loopback listener. The tripod unit tests use synthetic data.

### Stationary hardware check

Check SDK support before attempting a native IMU capture. In
[librealsense v2.58.1](https://github.com/realsenseai/librealsense/blob/v2.58.1/src/ds/d400/d400-motion.cpp#L174-L187),
D400 HID motion registration is compiled out on macOS. If the producer
identifies the camera but exits with code 4 and no motion profiles, use the
Linux guest check below. Administrator access cannot restore missing SDK
support. The native `--no-imu` example covers video only.

Run `./scripts/check-tripod.sh` on the Mac connected to the D455. Leave the
camera stationary and release any other app's stream first. Use only one
RealSense device. The script builds the native producer and captures left IR
and IMU for ten seconds. Docker is optional. Set `UPSTREAM_DIR` for a custom
OpenVINS checkout and `PYTHON` for a Python interpreter with NumPy.

The report in `build/tripod.*` includes device details, timing and the exit
code. The temporary recording is discarded. A pass requires changing image
data, at least five seconds of shared timestamps, monotonic samples near
30 Hz video and 200 Hz IMU, and plausible stationary motion and gravity.
These are smoke-test thresholds. A pass does not establish calibration
accuracy, precise synchronization or tracking performance in motion.

If macOS lists the D455 under USB but the SDK cannot enumerate it, close
other camera viewers and try `./scripts/check-tripod.sh --sudo-camera`.
This optional mode uses sudo for the local producer and its linked SDK.
Builds, report writing and stream validation run under your regular account.
It does not stop macOS camera services or change calibration.

### Linux guest and Docker check on Apple Silicon

For a local Ubuntu guest already configured with Docker and the
`openvins-d455:v9` image, run the following from the repository root.
Use `./scripts/apply.sh build/upstream` first if an OpenVINS checkout is
not already present there, or export `UPSTREAM_DIR`.

```sh
/usr/bin/python3 scripts/check-linux-camera.py
```

The host needs Homebrew QEMU, NumPy and a trusted local VM in
`~/d455_qemu` containing `jammy-arm64.img`, `efi-vars.fd`, `seed.iso` and
the guest SSH identity `vm_key`. Stop the guest and release other camera
viewers before running. The script requests sudo for QEMU USB passthrough.
It boots a temporary disk snapshot, copies EFI variables, forwards guest
SSH to loopback port 2222 and records the guest host key on first use.
The guest script selects the D455 video, USB and IIO devices and runs a
privileged container to configure motion sampling. Privileged mode can
access other guest devices too. Use the trusted temporary guest only.
To write an unvalidated ten-second recording, use a new
filename and run `scripts/camera-guest.sh openvins-d455:v9 > capture.ovss`.

The snapshot test uses the image's existing producer, which may differ from
the current source tree.
The report under `build/linux-tripod.*` includes the image ID and timing
checks. A pass covers stationary acquisition only.

To retain the infrared images and IMU data after a passing check, specify
`--save build/standstill.ovss`. Use a new file name each time. Recordings
may contain private imagery. The script leaves them local and writes their
SHA-256 digest to the report. This is a shared-timestamp check, not a
measurement of the camera-to-IMU time offset.

### Guided live OpenVINS motion check

After the stationary Linux check passes, use the same trusted VM and v9 image.
The temporary guest runs a privileged container with networking disabled.
It pipes live infrared and inertial measurements into OpenVINS for 84 seconds,
using static initialization with an acceleration threshold of 0.1 in a
temporary config copy. This copy permits a static gravity angle of up to
100 degrees from the default negative Z reference because the upright D455
measures close to negative Y. This broadens the accepted starting attitudes.
Keep the camera upright and still until the initialization cue.

```sh
/usr/bin/python3 scripts/check-linux-camera.py --live
```

Mark the starting pose. Hold the camera level facing a well-lit, detailed
scene. READY gives six seconds of warning. At MOVE, translate right 40 cm, then up 20 cm, then forward 20 cm in
separate legs. At RETURN, retrace the path. Allow 30 seconds each way. Hold still at the original pose
through the end. The terminal cues follow producer progress.

Each completed capture writes local files under `build/linux-live.*`.
The report records sensor counts and trial cues. The matching `.tum` file
contains initialized poses, `.yaml` records the trial estimator settings,
and `.ovvr` preserves OpenVINS results including keypoints, landmarks,
state uncertainty and timing messages. Raw camera frames are not saved in
live mode. Keep the files together for offline analysis.

Run `python3 scripts/trajectory.py build/linux-live.EXAMPLE.tum` with the
actual trajectory filename. This also works on older TUM-only trials.
Set `UPSTREAM_DIR` if the OVVR reader is outside `build/upstream`.

The checker measures the return relative to the first exported pose.
It reports when the estimate first exceeds 1.5 m and rejects displacement
above 15 cm during the final four seconds of the requested hold. Motion
during that hold can also trigger the check. The limits apply to this
guided exercise only. Independent reference measurements are needed to
verify scale and accuracy.
