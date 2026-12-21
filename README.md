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
| `d455_ovss_producer/` | **Custom C++ producer** that opens the D455 at the *per-sensor* API (not the pipeline) so IMU stays at its native 200 Hz while video streams independently, then writes an OVSS v1 stream to stdout for `ov_msckf_replay`. Thread-safe accel interpolator guards against first-sample extrapolation and hw-clock wraps; frame-index snapshot via `fetch_add` avoids a TOCTOU on the preview cadence. |
| `docker/Dockerfile` | Ubuntu 22.04 image that builds `librealsense` + OpenVINS (`ov_msckf_replay`) + the producer, no ROS. Trimmed deps (no `libboost-all-dev`), non-root runtime user, `set -eux` on every `RUN` for honest failure modes |
| `scripts/apply.sh` | Idempotent one-shot to stage an upstream checkout with patches + producer + Dockerfile applied |
| `patches/0001-ov_init-relax-min-valid-features-8-to-4.patch` | Relaxes the dynamic-initializer's minimum valid-feature count for low-texture indoor scenes |
| `patches/0002-rs_d455-estimator-config-tuning.patch` | D455-specific tuning for the `rs_d455` estimator config (propagation window, gravity-tilt tolerances including the static-init gate an upright D455 needs, GPU flag) |
| `NEXT_STEPS.md` | Status notes — what works today, what's still drifting, and the Kalibr-calibration path forward |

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

One script stages an upstream `open_vins` checkout, applies both patches, drops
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
./build/d455_ovss_producer --ir --width 640 --height 480 --fps 30 > stream.ovss
```

## Run

Inside the container (or on a native Linux host with the D455 attached):

```bash
d455_ovss_producer | ov_msckf_replay \
    /opt/openvins/config/rs_d455/estimator_config.yaml \
    --tum /tmp/d455_traj.tum
```

The resulting TUM trajectory can be plotted with `evo_traj` or `ov_eval`.

**Starting a run.** Hold the camera still for about 3 s, give it a firm
one-to-two-second shake, set it back, wait a second, then move. The static
initializer waits for an accelerometer jolt (spread above `init_imu_thresh`,
1.5 m/s²) after a still window; a smooth start never initializes. With
`--ir`, the producer turns the IR projector off so its dots are not tracked
as scene features (`--emitter` keeps it on).

**Scoring bench runs.** Record to a file and keep the replay's stdout, the
binary result stream with standard deviations, resets and zero-velocity
updates:

```bash
d455_ovss_producer > loop20_a.ovss
ov_msckf_replay /opt/openvins/config/rs_d455/estimator_config.yaml \
    --tum loop20_a.tum < loop20_a.ovss > loop20_a.ovvr
```

[Trajectory Lab](https://parall3led.github.io/mavlink-wasm-demo/trajectory-lab/)
imports the `.ovvr` directly, and its
[no-mocap protocol](https://github.com/parall3led/mavlink-wasm-demo/blob/main/docs/no-mocap-protocol.md)
scores a whole session of loops, lines and stationary runs with
`tools/bench.mjs`.

## Current status

The pipeline initializes, tracks features at ~30 fps, and ingests IMU at
native rate. Trajectory still drifts — the shipped `kalibr_imucam_chain.yaml`
is for zauberflote1's unit, not this one. See [`NEXT_STEPS.md`](NEXT_STEPS.md)
for the Kalibr calibration recipe and the stereo / `libmodal-flow` paths.

## License

MIT — see [`LICENSE`](LICENSE). The producer `#include`s headers from
[zauberflote1/open_vins](https://github.com/zauberflote1/open_vins), which is
GPLv3 — the combined binary therefore inherits GPLv3. The sources in this repo
are MIT so they can be reused independently.
