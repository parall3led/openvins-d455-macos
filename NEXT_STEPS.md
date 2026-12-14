# OpenVINS D455 — Next-Steps Menu

What is running today: a complete OpenVINS pipeline on Apple Silicon macOS via a QEMU Ubuntu VM with USB passthrough. The filter initializes, tracks features at ~30 fps, and ingests IMU at ~200 Hz native rate.

**Found while doing Option B:** the earlier live runs streamed IR-left (`--ir`) against `config/rs_d455/kalibr_imucam_chain.yaml`, which describes zauberflote1's unit's **color** camera (a different sensor, lens and position) — and the producer never turned off the IR dot projector, which defaults to on, so the tracker could follow a pattern that moves with the camera. Either is enough to make VIO drift. `d455_vio` now fixes both: it turns the projector off and writes this device's own calibration for the cameras it streams. It also streams the IMU in the z-down (FRD) axes the fork's static initializer treats as level, so the trial's 100° `init_static_gravity_max_angle` workaround isn't needed. Re-run the trial with it before changing estimator settings.

---

## Option A — Kalibr calibration of this D455 (highest remaining impact)

**Goal:** Replace the device-calibration starting point with a measured camera-to-IMU transform and time offset. The stereo pair is factory calibrated, but librealsense's IMU pose is a CAD value unless the IMU was custom-calibrated, and there is no time offset at all.

**Time:** ~1–2 hours, one-time.

**Steps:**
1. Print a Kalibr AprilGrid (PDF from the Kalibr wiki) and measure the tag size.
2. Record ~90 s of slow motion through every axis in front of it: `d455_vio --stereo --record /tmp/kalibr.ovss` (both IR cameras, so one Kalibr run covers both). This also saves `/tmp/kalibr.ovss.kalibr.yaml`, the device chain with the IMU in FRD axes.
3. Convert the stream to a ROS 1 bag with `/cam0/image_raw`, `/cam1/image_raw`, `/imu0` (to do: a small `rosbags` script — the topics already match the chain's `rostopic` fields).
4. Run `kalibr_calibrate_imu_camera` in the official ethz-asl/kalibr image with that bag, the target YAML, `kalibr_imu_chain.yaml` noise values, and the saved chain as the camchain (drop its `%YAML:1.0` first line — PyYAML rejects it).
5. Run with the result: `d455_vio --calib camchain-imucam.yaml` (add `%YAML:1.0` back as the first line). Keep `--imu-frame frd` streams — the calibration is only valid in the axes it was recorded in.
6. Replay the same recording with the old and new chain (`--replay … --calib …`) and compare return displacement and hold stability.

---

## Option B — Stereo mode: two cameras yes, stereo matching no

`d455_vio --stereo` streams IR-left + IR-right as OVSS cameras 0 and 1 with a shared hardware key per pair, sets `max_cameras: 2` and `force_camera_sync: true`, and writes both cameras — including the IR-right extrinsic from the factory stereo calibration — into the per-run Kalibr chain.

**What it does not give you:** the pinned fork (and its current master, the same commit) forces `use_stereo` off in `VioManagerOptions::enforce_stereo_guard()` ("Stereo association is temporarily disabled; each camera tracks monocular features"). So the second camera adds a second set of tracked features, not instant metric depth from the 95 mm baseline. The old note here saying that warning was stale was wrong. Real stereo needs that R&D path re-enabled in the fork and validated — a separate project.

On the synthetic CI stream, mono initializes from rest while the two-camera run never does (its initializer finds too few features with disparity). That may be a synthetic-scene artifact, so `d455_vio` defaults to mono: record one walk with `--stereo --record`, then `--replay` it with and without `--stereo`.

CI covers both without a camera: the calibration export runs against a librealsense software device on macOS, a golden chain is parsed with OpenCV, and the Linux container replays a synthetic stream through `d455_vio` in mono and two-camera mode, checking that OpenVINS used exactly the extrinsics it was given and that mono initializes from rest in FRD axes.

---

## Option C — Full "magnum opus" demo

**Goal:** Everything OpenVINS is designed to do, stacked for best live performance.

**Prerequisite:** Option A done (Option B as far as the fork allows).

**Additions:**
1. Enable zero-velocity updates (`d455_vio --set try_zupt=true`) — stops drift when the D455 is set down. Compare `zupt_only_at_beginning` true/false on the same `--replay` recording and watch for false stationary detections during slow motion.
2. Enable ARUCO fiducials (`use_aruco: true`) — stick a printed ArUco marker on a wall, OpenVINS uses it as an anchor and hard-corrects drift whenever it re-enters the camera's view.
3. Optionally wire the OVVR result stream into `zstudio` (the fork's PyQt inspector) — you'd see feature tracks drawn on each frame, the 3D sparse map, and the full state covariance. Lots of setup, but visually closest to "OpenVINS at its best."

**Payoff:** Production-grade VIO on a desk. Position estimate holds to sub-cm during normal motion, corrects to the ArUco marker's frame whenever it's seen, zeros out IMU bias drift when stationary.

---

## Context — what the fork is already set up for

The zauberflote fork of OpenVINS has code for:
- Multi-camera tracking with forced sync (stereo association itself is disabled in this fork — see Option B)
- Online calibration of camera intrinsics, extrinsics, and IMU-cam time offset (`calib_cam_*` already on in config)
- Dynamic initialization (already proven working tonight)
- ROS-free sensor stream protocol (OVSS v1 — what we wrote the producer around)
- A full Qt studio (`zstudio/`) for visualization and offline analysis

Everything added so far (producer, `d455_vio`, Docker image, viewer) stays valid for any of these next steps.
