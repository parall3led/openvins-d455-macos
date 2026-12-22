# OpenVINS on Intel RealSense D455 — Apple Silicon macOS

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Companion code for running [OpenVINS](https://github.com/rpng/open_vins) (MSCKF-based
visual-inertial estimator) live against an **Intel RealSense D455** on an Apple
Silicon Mac. Builds on the ROS-free fork by [zauberflote1](https://github.com/zauberflote1/open_vins),
which adds the OVSS sensor-stream protocol and a replay binary.

> **Visualize an actual run in the browser:** pipe the TUM output of
> `ov_msckf_replay` through
> [`mavlink-wasm-demo/src/tum_to_mavlink`](https://github.com/parall3led/mavlink-wasm-demo#replay-an-actual-vio-run)
> and drop the resulting `.bin` into the [live demo](https://parall3led.github.io/mavlink-wasm-demo/).

## What's in here

| Path | What |
| --- | --- |
| `d455_ovss_producer/` | **Custom C++ producer** that opens the D455 at the *per-sensor* API (not the pipeline) so IMU stays at its native 200 Hz while video streams independently, then writes an OVSS v1 stream to stdout for `ov_msckf_replay`. Frames are stamped at mid-exposure and each gyro sample gets the accelerometer interpolated at its own time (`timing.h`); frame-index snapshot via `fetch_add` avoids a TOCTOU on the preview cadence. |
| `d455_ovss_producer/d455_vio` | **Launcher.** Streams IR-left (or `--stereo` for both IR cameras), writes this device's own camera/IMU calibration into a per-run copy of the OpenVINS config, and keeps both the TUM trajectory and the estimator's result stream. `--record` / `--replay` re-run the same capture with different settings; `--calib` swaps in another calibration; `--still` is for a camera that will not move. |
| `d455_ovss_producer/kalibr_chain.h`, `device_calib.h` | Kalibr `camchain-imucam` export from librealsense's intrinsics and extrinsics graph (`d455_ovss_producer --write-calib`), plus the IMU-axis relabeling (`--imu-frame frd`) |
| `docker/Dockerfile` | Ubuntu 22.04 image that builds `librealsense` + OpenVINS (`ov_msckf_replay`) + the producer, no ROS. Trimmed deps (no `libboost-all-dev`), non-root runtime user, `set -eux` on every `RUN` for honest failure modes |
| `scripts/apply.sh` | Idempotent one-shot to stage an upstream checkout with patches + producer + Dockerfile applied |
| `patches/0001-ov_init-relax-min-valid-features-8-to-4.patch` | Relaxes the dynamic-initializer's minimum valid-feature count for low-texture indoor scenes. No effect with the shipped config, which has `init_dyn_use: false` |
| `patches/0002-rs_d455-estimator-config-tuning.patch` | D455-specific tuning for the `rs_d455` estimator config (propagation window, gravity-tilt tolerances including the static-init gate an upright D455 needs, GPU flag) |
| `docs/findings.md` | What the live trial and the synthetic runs showed, with numbers |
| `NEXT_STEPS.md` | What to do next, in order |

## Why this exists

Two things make D455 + OpenVINS on an Apple Silicon Mac annoying:

1. **No USB passthrough to Docker on macOS.** Docker Desktop's VM can't attach USB, so you can't run a Linux VIO container against your plugged-in camera directly.
2. **The RealSense pipeline API throttles IMU to the video sync rate.** Under QEMU USB passthrough, `pipe.start(cfg, cb)` only fires the motion callback — video never arrives. And the sync API (`pipe.wait_for_frames`) does deliver video but synchronises IMU down to ~30 Hz, which is far too slow for OpenVINS's static initializer to detect motion.

The fix: run the ROS-free OpenVINS replay binary in a **QEMU Ubuntu VM** with D455 USB passthrough, and feed it from a producer that opens the D455 sensors **individually** — video via the video sensor's callback, motion via the motion sensor's callback — each at its native rate.

## How it fits together

```
┌────────────────────────── Apple Silicon Mac ─────────────────────────┐
│                                                                      │
│   D455 USB  ─────▶  QEMU Ubuntu VM (USB passthrough)                 │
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

One script stages an upstream `open_vins` checkout, applies the patches, drops
the producer in under `tools/`, and copies the Dockerfile up to the build root:

```bash
# Clone this repo, then:
./scripts/apply.sh                 # clones zauberflote1/open_vins next door
# or: ./scripts/apply.sh /path/to/existing/open_vins

cd ../open_vins
docker build -t openvins-d455 .
```

`apply.sh` is idempotent — already-applied patches are detected and skipped,
so re-running after a pull is safe.

### Native macOS (producer only)

The producer itself builds standalone on macOS against a locally-built
`librealsense` — useful for debugging the stream without launching the VM:

```bash
cd d455_ovss_producer
cmake -S . -B build -DREALSENSE_DIR=$HOME/realsense_build/librealsense
cmake --build build
./build/d455_ovss_producer --no-imu --ir --width 640 --height 480 --fps 30 > stream.ovss
./build/d455_ovss_producer --stereo --imu-frame frd --write-calib d455-chain.yaml
```

Drop `--no-imu` only if your librealsense build exposes the D455's IMU on
macOS. If it does not, the producer (and `--write-calib`) exits with code 4,
"motion profiles missing"; use the Linux VM for anything that needs the IMU.

Outside a staged `open_vins` tree, add `-DOV_CORE_INCLUDE=<open_vins>/ov_core/src`.
Add `-DD455_BUILD_TESTS=ON` and run `ctest --test-dir build` to check the
calibration export (against a librealsense software device) and the sample
timing. No camera needed.

## Run

Inside the container (or on a native Linux host with the D455 attached):

```bash
d455_vio                                   # IR-left, Ctrl-C to stop
d455_vio --stereo --record /tmp/walk.ovss  # both IR cameras, keep the capture
d455_vio --replay /tmp/walk.ovss --set num_pts=300      # re-run it with one change
d455_vio --still                           # tripod: the camera will not move
```

**Start every run the same way:** hold still 3 s, shake firmly for 1–2 s, set
the camera back, wait 1 s, then move. The estimator starts on an accelerometer
jolt (spread above `init_imu_thresh`, 1.5 m/s²) that follows a still spell.
Without the shake it starts late, once your steps are bumpy enough, or not at
all. If it never starts, `d455_vio` says so, gives the likely reason and exits
with status 3.

Each run:

- streams **IR-left** (or, with `--stereo`, IR-left + IR-right as two
  hardware-synchronized cameras) with the **IR dot projector off** — its
  pattern moves with the camera and would be tracked as scene texture. The
  pinned OpenVINS fork has stereo matching disabled (`enforce_stereo_guard`),
  so `--stereo` means two cameras tracked separately, not stereo depth;
- writes a Kalibr chain for exactly those cameras from **this device's**
  calibration (`d455_ovss_producer --write-calib`) into a temporary copy of
  `config/rs_d455`, sets `max_cameras` (and `force_camera_sync` for two
  cameras), and declares the global shutters.
  The shipped `kalibr_imucam_chain.yaml` describes another unit's *color*
  camera and is not used;
- streams the IMU in **x-forward, y-right, z-down** axes (`--imu-frame frd`).
  The fork's static initializer measures tilt from -z, so an upright camera
  reads near 0° instead of near 90°. A calibration is only valid in the axes
  it was made in;
- accepts any starting tilt (`init_static_gravity_max_angle: 180`, from
  `patches/0002`). The fork's 5° default is too tight for a hand or a cradle
  even in FRD axes: at 7° the estimator started late on a wrong gravity
  direction and ended 1.2 m off, against 2.5 cm with the gate open;
- writes the trajectory to `/tmp/d455_traj.tum` and the estimator's result
  stream (states, feature tracks, warnings, the end-of-run summary) to
  `/tmp/d455_results.ovvr`, readable with `zstudio.stream.read_results`. The
  estimator's log is kept beside it as `d455_results.ovvr.log`.

The TUM trajectory can be plotted with `evo_traj` or `ov_eval`. The producer
and replay binary still compose by hand (`d455_ovss_producer --ir
--imu-frame frd | ov_msckf_replay …`) as long as the config's chain was
written with the same options.

**Zero-velocity updates.** A camera that does not move gives no parallax, so
the filter runs on the IMU alone and drifts by metres. `--still` turns on
zero-velocity updates, which hold it to centimetres. Do not use it for moving
runs: it freezes the state while a walk is starting and costs scale.

**Scoring bench runs.** Name recordings after their route and keep the result
stream:

```bash
d455_vio --record loop20_a.ovss --results loop20_a.ovvr --tum loop20_a.tum
```

[Trajectory Lab](https://parall3led.github.io/mavlink-wasm-demo/trajectory-lab/)
imports the `.ovvr` directly, and its
[no-mocap protocol](https://github.com/parall3led/mavlink-wasm-demo/blob/main/docs/no-mocap-protocol.md)
scores a whole session of loops, lines and stationary runs with
`tools/bench.mjs`.

## Current status

The pipeline initializes, tracks features at ~30 fps and ingests IMU at native
rate. The one guided live trial drifted by over 100 m. Its known faults are
fixed here: another unit's color calibration used for the IR camera, the IR
projector left on, and start-of-readout frame stamps.

**None of these fixes has run on a real D455 yet.** On synthetic D455
recordings with known ground truth, this branch closes a 20 m loop to
0.15–0.26% of its length. That is a best case; see
[`docs/findings.md`](docs/findings.md) for the numbers and their limits, and
[`NEXT_STEPS.md`](NEXT_STEPS.md) for the first hardware session.

## License

MIT — see [`LICENSE`](LICENSE). The producer `#include`s headers from
[zauberflote1/open_vins](https://github.com/zauberflote1/open_vins), which is
GPLv3 — the combined binary therefore inherits GPLv3. The sources in this repo
are MIT so they can be reused independently.
