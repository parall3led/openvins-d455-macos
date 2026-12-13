# D455 live trial findings

The Apple Silicon host ran OpenVINS in a temporary Ubuntu guest with the
v9 image. The guided run collected 2,486 infrared frames and 16,712 IMU
samples. The estimator initialized and exported 2,120 poses spanning
71.14 seconds. The longest interval between poses was 0.100 seconds.

The estimated distance from the first pose crossed 1.5 m after 20.50 s,
peaked at 109.41 m and reached a median of 107.13 m over the final second.
The estimate moved 17.35 m in the final four seconds alone. These are
estimated displacements during a short out-and-back exercise. No independent
ground truth was recorded.

Earlier attempts sometimes produced video without IMU samples. The live
launcher checks both streams before cueing movement. The upright camera
also measured gravity near negative Y, about 94 degrees from the estimator's
negative Z reference. The temporary static initialization setting allows
that orientation. Passing initialization alone does not establish accuracy.

## What to check next

The original trial discarded the estimator result stream. Its pose history
cannot distinguish lost visual constraints from timing or calibration errors.
On the next run, compare tracked keypoints, MSCKF and SLAM feature counts,
zero-velocity updates and position uncertainty around the onset of drift.
Check ingest drops and time offsets before changing calibration. Compare
one setting at a time on repeatable motion with measured reference points.

## Option A — Kalibr calibration of this D455

**Goal** — Measure the camera-to-IMU transform for the actual device and
compare it with the shipped calibration.

**Time:** ~1–2 hours, one-time.

**Steps:**
1. Print a kalibr target (checkerboard or AprilGrid, PDF from kalibr repo).
2. Install kalibr in a separate Docker image (there's an official ethz-asl/kalibr image).
3. Record a bag with your D455 streaming stereo IR + IMU while slowly dancing the camera in front of the target (every DOF for ~90 s). We can reuse the Ubuntu VM — add rosbag recording to the producer.
4. Run `kalibr_calibrate_imu_camera` on the bag.
5. Drop the resulting `camchain-imucam.yaml` into `config/rs_d455/kalibr_imucam_chain.yaml`.
6. Repeat the same guided motion and compare the return displacement and
   hold stability against the baseline. Keep the starting orientation and
   initialization settings consistent.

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
1. The live trial already enables zero-velocity updates at initialization. Compare against a run with `zupt_only_at_beginning: false` and check for false stationary detections during slow movement.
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
