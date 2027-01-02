# OpenVINS D455: next steps

The code side is ready for hardware. Nothing below marked *not yet run* has
been tried on a real D455. The evidence is in
[`docs/findings.md`](docs/findings.md).

## 1. First hardware session (started 28 December 2026)

Steps 1 and 2 and two desk runs are done
([results](docs/findings.md#first-native-session-28-december-2026)). The loop is
*not yet run*. Walk it in daylight and leave the exposure alone
([why](docs/findings.md#exposure-in-a-dim-room)).

1. Build: `./scripts/build-macos.sh`. Add `native/bin` to your `PATH`, or write
   it out as below.
2. Set the camera down and check it: `sudo native/bin/d455_check camera`. Fix
   anything it reports before recording. Brightness should be over 60.
3. Tape two marks and measure the straight line between them, say 5.50 m. Record
   one 20 m loop from the first mark, past the second, and back:
   `sudo native/bin/d455_vio --loop --length 5.50 --record loop20_a.ovss`
   Hold still 3 s and shake until it says `TRACKING STARTED`. Set it on the first
   mark, wait 2 s, and walk. Set it down on the second mark for 2 s on the way.
   Set it back on the first mark, wait 3 s, and press Ctrl-C.
4. Read the producer's messages. Expect `IR emitter off` and `frames stamped
   at mid-exposure`. The camera and IMU clocks should both read `Global Time`.
   Report any `warning:` line before walking further.
5. It ends with PASS, or with what is wrong. Then check the
   recording before walking more. Run
   `native/bin/d455_vio --replay loop20_a.ovss --keep-config`, then
   `node tools/preflight.mjs loop20_a.ovss <config dir>/estimator_config.yaml`
   from [mavlink-wasm-demo](https://github.com/parall3led/mavlink-wasm-demo).
6. If it passes, record the rest of the
   [no-mocap protocol](https://github.com/parall3led/mavlink-wasm-demo/blob/main/docs/no-mocap-protocol.md),
   three of each. Use `--still` only for its zero-velocity stationary runs
   (`still_zupt`).

## 2. Calibrate from the session

The device calibration has factory camera values, but librealsense's IMU pose
is a CAD value and there is no time offset. The loops can supply both:

```bash
mkdir -p pass2
node tools/bench.mjs --imucam loop20_a.ovss.kalibr.yaml --write-imucam recal.yaml loop20_*.ovvr
d455_vio --replay loop20_a.ovss --calib recal.yaml --results pass2/loop20_a.ovvr   # and _b, _c
```

Score pass 2, write a new file from it, and repeat until the calibration moves
by less than about 0.3° and 1.5 cm. If it never settles, the problem is
something online calibration cannot fix: blur, texture, light or timing.

## 3. Kalibr, as an independent check

Worth doing if step 2 does not settle, or to confirm its answer.

1. Print a Kalibr AprilGrid and measure the tag size.
2. Record ~90 s of slow motion through every axis in front of it with
   `d455_vio --stereo --record kalibr.ovss`. This also saves
   `kalibr.ovss.kalibr.yaml`, with the IMU in FRD axes.
3. Convert the recording to a ROS 1 bag, `kalibr.bag`. It needs no ROS, and the
   bag is as large as the recording, about 25 MB/s for two cameras:

   ```bash
   python3 -m pip install rosbags
   python3 scripts/ovss_to_bag.py kalibr.ovss
   ```

4. Kalibr reads its files with PyYAML, which rejects the `%YAML:1.0` first line,
   and wants the IMU values at the top level, not under `imu0:`. Drop that line
   from the chain (`sed 1d kalibr.ovss.kalibr.yaml > cams.yaml`) and write
   `imu.yaml` with the noise values of `kalibr_imu_chain.yaml`:

   ```yaml
   rostopic: /imu0
   update_rate: 200.0
   accelerometer_noise_density: 0.00207649074
   accelerometer_random_walk: 0.00041327852
   gyroscope_noise_density: 0.00020544166
   gyroscope_random_walk: 0.00001110622
   ```

   Then, on a machine with Kalibr:
   `kalibr_calibrate_imu_camera --bag kalibr.bag --cams cams.yaml --imu imu.yaml --target aprilgrid.yaml`
5. Put `%YAML:1.0` back on top of `kalibr-camchain-imucam.yaml` and run
   `d455_vio --calib` with it.

*Not yet run:* the converter has only seen synthetic recordings. ROS's own
`rosbag` package reads its bags back unchanged; Kalibr has not been tried on one.

## 4. Your unit's IMU noise

Leave the camera on something solid for 3 hours, for example overnight. A cold
start and the odd bump are fine;
[ovss-imu-cal](https://github.com/parall3led/ovss-imu-cal) cuts them out.

```bash
sudo native/bin/d455_ovss_producer --imu-only --seconds 10800 > still.ovss
ovss-imu-cal still.ovss --reference d455 --for filter \
  --chain native/config/rs_d455/kalibr_imu_chain.yaml --output my_imu.yaml
native/bin/d455_vio --replay loop20_a.ovss --imu-chain my_imu.yaml
```

Treat it as a check on the unit, not a way to gain accuracy. In simulation a
normal D455 does equally well with the shipped values
([findings](docs/findings.md#imu-noise-values)). It matters if yours is far from
normal: in the lab's rehearsal, an IMU five times noisier than its YAML left
loops fine and made 10 m lines up to 29% short.

## Open questions

- **Two cameras.** The fork forces stereo matching off
  (`enforce_stereo_guard`), so `--stereo` adds a second set of tracked
  features, not depth from the 95 mm baseline. On the synthetic test stream the
  two-camera run never starts. Record one walk with `--stereo` and replay it both ways.
- **Dynamic initialization.** Untested here in a case where the static
  initializer does not fire first.
- **ArUco anchors** (`use_aruco: true`). Untried.
- **zstudio's own bridge.** `build-macos.sh --studio` builds it: RGB, IMU at
  400 Hz and brightness control. Compare it with this producer on the same walk.
- **Navigation supervisor.** Not connected to the estimator yet.
