# OpenVINS on Intel RealSense D455 — Apple Silicon macOS

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Companion code for running [OpenVINS](https://github.com/rpng/open_vins) (MSCKF-based
visual-inertial estimator) live against an **Intel RealSense D455** on an Apple
Silicon Mac. Everything runs natively: no VM, no Docker, no ROS. Builds on
[Tupi VINS](https://github.com/VultureAI-LA/tupi_vins), the continuation of
zauberflote1's ROS-free fork, which adds the OVSS sensor-stream protocol and a
replay binary.

```bash
./scripts/build-macos.sh          # once, without sudo
sudo native/bin/d455_vio          # D455 on USB 3; Ctrl-C to stop
```

> **Visualize an actual run in the browser:** pipe the TUM output of
> `ov_msckf_replay` through
> [`mavlink-wasm-demo/src/tum_to_mavlink`](https://github.com/parall3led/mavlink-wasm-demo#replay-an-actual-vio-run)
> and drop the resulting `.bin` into the [live demo](https://parall3led.github.io/mavlink-wasm-demo/).

## What's in here

| Path | What |
| --- | --- |
| `d455_ovss_producer/` | **Custom C++ producer** that opens the D455 at the *per-sensor* API (not the pipeline) so IMU stays at its native 200 Hz while video streams independently, then writes an OVSS v1 stream to stdout for `ov_msckf_replay`. Frames are stamped at mid-exposure and each gyro sample gets the accelerometer interpolated at its own time (`timing.h`); frame-index snapshot via `fetch_add` avoids a TOCTOU on the preview cadence. |
| `d455_ovss_producer/d455_vio` | **Launcher.** Streams IR-left (or `--stereo` for both IR cameras), writes this device's own camera/IMU calibration into a per-run copy of the OpenVINS config, and keeps both the TUM trajectory and the estimator's result stream. `--loop`, `--line` and `--still` check the run when it ends; `--record` / `--replay` re-run the same capture with different settings; `--calib` swaps in another calibration. |
| `d455_ovss_producer/kalibr_chain.h`, `device_calib.h` | Kalibr `camchain-imucam` export from librealsense's intrinsics and extrinsics graph (`d455_ovss_producer --write-calib`), plus the IMU-axis relabeling (`--imu-frame frd`) |
| `scripts/build-macos.sh` | Native build with Homebrew into `native/`. `--studio` adds zstudio, the live viewer, and its own camera bridge |
| `d455_ovss_producer/d455_check` | Checks the camera at rest before a run, and the trajectory after one |
| `scripts/ovss_to_bag.py` | Turns a recording into a ROS 1 bag for Kalibr, without ROS |
| `scripts/check.sh`, `install-hook.sh` | Every check, on your own machine, and a hook that runs them before each push |
| `scripts/upstream.sh`, `apply.sh` | The pinned OpenVINS revision, and the script that stages it with this repo's patch and producer |
| `patches/0002-rs_d455-estimator-config-tuning.patch` | D455-specific tuning for the `rs_d455` estimator config (propagation window, gravity-tilt tolerances including the static-init gate an upright D455 needs, GPU flag) |
| `docker/Dockerfile` | The same pipeline for a **Linux** host, with a non-root runtime user |
| `supervisor/` | A C++ state machine that decides when a pose may be used, with fault-injection tests. **Not connected to anything yet**: no run uses it ([docs](docs/state_machine.md)) |
| `docs/findings.md` | What the live trial and the synthetic runs showed, with numbers |
| `NEXT_STEPS.md` | What to do next, in order |

## How it fits together

```
 D455 ──USB──▶ d455_ovss_producer ──OVSS──▶ ov_msckf_replay ──▶ trajectory (.tum)
               root (sudo)                   you                 results    (.ovvr)
```

- **Why sudo.** The macOS camera driver holds the D455, and only root can take
  it over. `d455_vio` runs the camera program as root and nothing else: the
  estimator, and every file it writes, stay yours. Without `sudo` in front, it
  asks for your password itself. `--replay` never needs it.
- **Why a separate camera program.** librealsense's synchronizing calls hand out
  the IMU at the video rate, too slow for OpenVINS to see the start of motion.
  The producer opens each sensor on its own, at its own rate.

## Build

### macOS

[Homebrew](https://brew.sh) and the Xcode command-line tools, then:

```bash
./scripts/build-macos.sh
```

It installs `cmake`, `eigen`, `opencv` and `librealsense`, and builds into
`native/`. Re-run it after a pull. To use a librealsense you built yourself, set
`REALSENSE_DIR` to its source tree.

For the live viewer, add `--studio`; the script prints the two commands to run.

### Linux

```bash
./scripts/apply.sh                 # stages OpenVINS next door, in ../open_vins
cd ../open_vins && docker build -t openvins-d455 .
docker run --rm -it --privileged -v /dev:/dev -v /tmp:/tmp openvins-d455 d455_vio
```

### Checks

```bash
./scripts/check.sh           # everything that needs no camera
./scripts/check.sh --live    # also whole runs through sudo, with a recorded stream as the camera
./scripts/check.sh --upstream   # also whether the patch still applies to the newest Tupi VINS
./scripts/install-hook.sh    # once per clone: every push then runs check.sh first
```

On a Mac this includes the native build, and the camera program on a
librealsense software device. On Linux it runs the rest and says what it left out.
Nothing runs on GitHub by itself; the workflows are started by hand.

## Run

```bash
sudo native/bin/d455_check camera                      # first: 10 s with the camera at rest
sudo native/bin/d455_vio                               # IR-left, Ctrl-C to stop
sudo native/bin/d455_vio --loop --record loop20_a.ovss # a loop back to its mark: keep it, and check it
sudo native/bin/d455_vio --line --length 10 --record line10_a.ovss   # 10 m of tape: check the distance
sudo native/bin/d455_vio --still                       # tripod: the camera will not move
sudo native/bin/d455_vio --stereo --record walk.ovss   # both IR cameras
native/bin/d455_vio --replay walk.ovss --set num_pts=300   # re-run it with one change
native/bin/d455_vio --replay walk.ovss --imu-chain mine.yaml   # with your unit's IMU noise
sudo native/bin/d455_ovss_producer --imu-only --seconds 10800 > still.ovss   # 3 h of IMU for ovss-imu-cal
```

**Start every run the same way:** hold still 3 s, then shake firmly until it says
`TRACKING STARTED`. Set the camera on its mark, wait 2 s, then move. The
estimator starts on an accelerometer
jolt (spread above `init_imu_thresh`, 1.5 m/s²) that follows a still spell.
Without the shake it starts late, once your steps are bumpy enough, or not at
all. If it never starts, `d455_vio` says so, gives the likely reason and exits
with status 3.

With no camera plugged in, the camera program waits 30 s and then gives up. To
wait longer, add `-- --wait 300` (0: until Ctrl-C).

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
- writes the trajectory (`.tum`), the estimator's result stream (`.ovvr`:
  states, feature tracks, warnings, the end-of-run summary, readable with
  `zstudio.stream.read_results`) and its log (`.ovvr.log`). They go beside the
  recording under its name, or to `/tmp/d455_traj.tum` and
  `/tmp/d455_results.ovvr` without one;
- shows when tracking starts, how it is doing every 5 s, and any error. The rest
  of the estimator's log is in the file, or on screen with `--verbose`;
- keeps recording if the estimator fails (exit status 4), so the walk can be
  replayed, and never writes over an earlier recording.

The TUM trajectory can be plotted with `evo_traj` or `ov_eval`. The producer
and replay binary still compose by hand (`d455_ovss_producer --ir
--imu-frame frd | ov_msckf_replay …`) as long as the config's chain was
written with the same options.

**Exposure.** Leave it to the camera, and add light. In a dim room auto-exposure
uses the whole frame time: at 32 ms a 60°/s turn smears the image by 14 px. That
looks bad, but capping it is worse. The camera has no gain left to make up for
the lost light, and in simulation a dark, noisy image at 8 ms cost two to four
times the accuracy that the blur did ([findings](docs/findings.md#exposure-in-a-dim-room)).
`d455_check camera` prints the exposure, the smear and the brightness, and says
when it is too dark. `--max-exposure MS` is for good light and fast motion, as
long as the brightness stays above about 60 of 255.

**Zero-velocity updates.** A camera that does not move gives no parallax, so
the filter runs on the IMU alone and drifts by metres. `--still` turns on
zero-velocity updates, which hold it to centimetres. Do not use it for moving
runs: it freezes the state while a walk is starting and costs scale.

**Checking a run.** `d455_check` says PASS, or lists what is wrong:

- `sudo native/bin/d455_check camera` (`--stereo` for both cameras) runs the
  camera for 10 s at rest. It fails on a wrong frame or IMU rate, dropped data,
  camera and IMU on different clocks, a frozen image, or gyro and gravity
  readings that do not fit a camera at rest.
- `native/bin/d455_check run loop20_a.ovvr` checks a loop that ends on its
  starting mark and is held still there for 3 s. It fails when the estimate
  ends more than 2% of the path (at least 15 cm) from its start, creeps during
  the hold, runs away, or was interrupted. Use `--line` for a run that ends
  elsewhere and `--still` for a tripod run. `d455_vio` runs it for you when given
  `--loop`, `--line` or `--still`.
- `--length M` adds the distance to a second mark, against a tape. A closed loop
  can still be several percent too large, so do this at least once. A line ends
  on that mark; on a loop, set the camera down on it for 2 s on the way round.
  Over 5% off is a failure.

It catches a bad session on the spot. It does not measure accuracy; that takes
the scoring below.

**Scoring bench runs.** Name recordings after their route and keep the result
stream:

```bash
sudo native/bin/d455_vio --loop --record loop20_a.ovss      # also writes loop20_a.ovvr and .tum
```

[Trajectory Lab](https://parall3led.github.io/mavlink-wasm-demo/trajectory-lab/)
imports the `.ovvr` directly, and its
[no-mocap protocol](https://github.com/parall3led/mavlink-wasm-demo/blob/main/docs/no-mocap-protocol.md)
scores a whole session of loops, lines and stationary runs with
`tools/bench.mjs`.

## Current status

**It tracks on a real D455 at rest; a walk is still to come.** On 28 December
2026 the native build ran on a MacBook Pro with a D455: rates, clocks and
gravity were right, and two desk runs moved 7 cm and 1 cm at most after the
camera was set down. An earlier live trial, on an older setup, drifted by over
100 m. Its known faults are fixed here: another unit's color calibration used for
the IR camera, the IR projector left on, and start-of-readout frame stamps.

On synthetic D455 recordings with known ground truth, it closes a 20 m loop to
about 0.3% of its length. That is a best case; see
[`docs/findings.md`](docs/findings.md) for the numbers and their limits, and
[`NEXT_STEPS.md`](NEXT_STEPS.md) for what comes next.

## License

MIT — see [`LICENSE`](LICENSE). The producer `#include`s headers from
[Tupi VINS](https://github.com/VultureAI-LA/tupi_vins), which is
GPLv3 — the combined binary therefore inherits GPLv3. The sources in this repo
are MIT so they can be reused independently.
