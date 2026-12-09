# OpenVINS D455 — Next-Steps Menu

What is running today: a complete OpenVINS pipeline on Apple Silicon macOS via a QEMU Ubuntu VM with USB passthrough. The filter initializes, tracks features at ~30 fps, and ingests IMU at ~200 Hz native rate. Trajectory drifts because the IMU-camera extrinsics in the shipped `config/rs_d455/kalibr_imucam_chain.yaml` are not for this specific D455 unit.

Pick one (or all) of the following when you resume:

---

## Option A — Kalibr calibration of this D455 (highest impact)

**Goal:** Replace the shipped extrinsics with calibration numbers specific to your device. Without this, VIO always drifts regardless of other settings.

**Time:** ~1–2 hours, one-time.

**Steps:**
1. Print a kalibr target (checkerboard or AprilGrid, PDF from kalibr repo).
2. Install kalibr in a separate Docker image (there's an official ethz-asl/kalibr image).
3. Record a bag with your D455 streaming stereo IR + IMU while slowly dancing the camera in front of the target (every DOF for ~90 s). We can reuse the Ubuntu VM — add rosbag recording to the producer.
4. Run `kalibr_calibrate_imu_camera` on the bag.
5. Drop the resulting `camchain-imucam.yaml` into `config/rs_d455/kalibr_imucam_chain.yaml`.
6. Set `init_gravity_max_angle` back to the default `45.0` and re-run — trajectory should hold scale/direction within a few percent.

**Payoff:** With the shipped extrinsics the filter diverges almost immediately; with device-specific Kalibr output OpenVINS typically holds sub-10 cm absolute error over 50 m of walking on D455-class hardware. Every published OpenVINS benchmark number depends on this step.

---

## Option B — Stereo mode (medium impact)

**Goal:** Use both IR cameras instead of just IR-left. Stereo gives OpenVINS a real-metric baseline so it needs less motion to initialize and tracks more features through fast motion.

**Time:** ~30 min of code + rebuild.

**Steps:**
1. Extend `tools/d455_ovss_producer/d455_ovss_producer.cpp` to open BOTH `INFRARED` index 1 and 2 as separate OVSS camera streams (camera id 0 and 1).
2. In `config/rs_d455/estimator_config.yaml` set `max_cameras: 2` and `use_stereo: true`.
3. Add a second camera entry to `kalibr_imucam_chain.yaml` for the IR-right extrinsic (the D455 stereo baseline is 95 mm along the X axis, `T_cam1_cam0` is well known).
4. Rebuild the v9 image to v10, run the same launcher.

**Payoff:** Faster, more reliable initialization; better tracking during motion; smaller long-run drift even without Option A.

---

## Option C — Full "magnum opus" demo

**Goal:** Everything OpenVINS is designed to do, stacked for best live performance.

**Prerequisite:** Options A and B done.

**Additions:**
1. Enable zero-velocity updates (`try_zupt: true`) — stops drift when the D455 is set down. Already in the config, just turn it on after calibration.
2. Enable ARUCO fiducials (`use_aruco: true`) — stick a printed ArUco marker on a wall, OpenVINS uses it as an anchor and hard-corrects drift whenever it re-enters the camera's view.
3. Optionally wire the OVVR result stream into `zstudio` (the fork's PyQt inspector) — you'd see feature tracks drawn on each frame, the 3D sparse map, and the full state covariance. Lots of setup, but visually closest to "OpenVINS at its best."

**Payoff:** Production-grade VIO on a desk. Position estimate holds to sub-cm during normal motion, corrects to the ArUco marker's frame whenever it's seen, zeros out IMU bias drift when stationary.

---

## Context — what the fork is already set up for

The zauberflote fork of OpenVINS has code for:
- Stereo tracking (`use_stereo: true`; the warning "Stereo Tracking is under R&D, release coming soon" is from an older message that no longer reflects state)
- Online calibration of camera intrinsics, extrinsics, and IMU-cam time offset (`calib_cam_*` already on in config)
- Dynamic initialization (already proven working tonight)
- ROS-free sensor stream protocol (OVSS v1 — what we wrote the producer around)
- A full Qt studio (`zstudio/`) for visualization and offline analysis

Everything we added tonight (producer, launcher, Docker image, viewer) stays valid for any of these next steps. See `project_openvins_d455_macos.md` in Claude memory for the full build map and gotchas.
