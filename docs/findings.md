# Findings

What the live trial and the synthetic runs showed. Unless noted, OpenVINS is
zauberflote1/open_vins 420c565, the revision pinned until 21 December 2026,
with the patches of that time.

## Moving to Tupi VINS

The same six synthetic recordings (`synth_d455`, seeds 1-3, the `rs_d455`
configuration) through the old pin and VultureAI-LA/tupi_vins 0c7f1e0, 54
commits later. Medians of three, range in brackets:

| | 420c565 | 0c7f1e0 |
| --- | ---: | ---: |
| 20 m loop, RMSE | 0.027 m (0.026 to 0.031) | 0.028 m (0.025 to 0.034) |
| 20 m loop, gap | 0.33% (0.28 to 0.35) | 0.26% (0.24 to 0.36) |
| 10 m line, scale error | +1.2% (-1.5 to +1.6) | +1.2% (+0.9 to +1.3) |

No regression, and too few runs to claim an improvement.

## How the synthetic numbers were made

[`synth_d455`](https://github.com/parall3led/mavlink-wasm-demo/blob/main/src/synth_d455.cpp)
renders a textured room along a walked route with exact ground truth. The
recording's IMU was relabelled to FRD axes, as `--imu-frame frd` does, and run
through `d455_vio --replay`. Scores come from Trajectory Lab's `bench.mjs`.

They are a **best case**: even light, rich texture, no motion blur, and an IMU
exactly as noisy as its YAML. The camera starts pitched 7°. Unless noted, each
figure is the median of three runs, with the range in brackets.

## Live trial (13 December 2026)

One guided out-and-back run: 2,120 poses over 71 s, no ground truth. The
estimate passed 1.5 m after 20.5 s, peaked at 109 m, and moved 17 m in the
last 4 s. The result stream was not kept, so the cause cannot be separated.
Known faults in that setup:

- the IR-left stream ran against another unit's **color** calibration;
- the IR dot projector was on, a pattern that moves with the camera;
- frames were stamped at start of readout, not mid-exposure.

A fourth possibility: a camera held still without zero-velocity updates drifts
like this even when nothing is wrong (below). The next recording can tell.

## First native session (28 December 2026)

The macOS build on a real D455 (firmware 5.17.0.10), indoors at night.

- **Camera at rest: pass.** IMU 199.8 Hz, longest gap 5 ms; IR-left 30.0 Hz,
  longest gap 34 ms; both clocks `Global Time`; acceleration 9.862 m/s².
- **Desk runs (`--still`): the estimator starts and holds.** Drift is the
  farthest it moved after the camera was set down; ZUPT disparity is how far the
  tracked points jitter from frame to frame.

  | | No cap | `--max-exposure 8` |
  | --- | ---: | ---: |
  | Exposure | 32.0 ms | 8.0 ms |
  | Drift | 7 cm over 34 s | 1 cm over 15 s |
  | Tracks | about 119 | about 133 |
  | ZUPT disparity | about 0.1 px | about 0.45 px |
  | Brightness | not measured | 29 of 255 |

  One run each, so the drift figures are not a comparison.
- **32 ms is nearly the whole frame time.** At this focal length a 60°/s turn
  smears it by 14 px. A resting camera does not show that; a walk would.
- **The cap works, but the room was too dark for it.** The jitter rose about
  fourfold, close to the 0.5 px where zero-velocity updates stop, and some frames
  went over. The next section asks which of the two is worse on a walk.
- **`d455_check` failed both runs for the shake.** The estimator starts on the
  first jolt, and the second shake ended over 8 s later. The checker looked for
  rest in the estimated position, with a time limit. It now looks in the
  images: tracked points stay put only when the camera does. Through the real
  estimator, a synthetic late shake then passes (1 to 2 cm) and a resting run
  without zero-velocity updates still fails (12.6 m).

## Exposure in a dim room

Is a blurred image worse than a dark one? `synth_d455` with three additions,
which are not in its repository: the view averaged over the exposure, light
collected in proportion to it, and noise that does not depend on it. The noise
was set to match the desk runs above. At full light a resting camera jitters by
0.12 px (measured: about 0.1), and at a quarter of it by 0.43 px (about 0.45),
at brightness 33 (29).

Four seeds each; medians with the range in brackets. The 20 m loop turns at up
to 61°/s, the 10 m loop, walked at 1.6 m/s, at up to 157°/s.

| Light, exposure | Brightness | 20 m loop, RMSE | 10 m loop, RMSE |
| --- | ---: | ---: | ---: |
| Good, 8 ms | 126 | 0.029 m (0.021 to 0.032) | 0.019 m (0.016 to 0.020) |
| Good, 32 ms | 126 | 0.031 m (0.030 to 0.032) | not run |
| Dim, 32 ms (no cap) | 126 | 0.037 m (0.029 to 0.158) | 0.052 m (0.029 to 0.066) |
| Dim, capped at 16 ms | 63 | 0.060 m (0.044 to 0.191) | 0.046 m (0.028 to 0.184) |
| Dim, capped at 8 ms | 32 | 0.136 m (0.090 to 2.567) | 0.099 m (0.041 to 0.371) |
| Dim, capped at 4 ms | 16 | 0.328 m (0.204 to 0.467) | not run |

- **In a dim room, do not cap the exposure.** 8 ms was two to four times worse
  than the blur it avoids, and one of the four 20 m loops was off by metres. This
  repo's first advice, `--max-exposure 8` indoors at night, was wrong.
- **Blur alone cost little here:** 32 ms in good light was as good as 8 ms.
- **Good light beats every setting**, and leaves auto-exposure short by itself.
- The rendered room has strong texture at every scale, which survives blur better
  than a plain wall would. A real walk has to confirm this.

## Starting up

| Same 20 m walk, camera pitched 7° | Tilt gate 5° (fork default) | Tilt gate 180° (`patches/0002`) |
| --- | --- | --- |
| IMU in camera axes | never starts | starts, 0.025 m RMSE |
| IMU in FRD axes | starts late on wrong gravity, **1.2 m RMSE** | starts, 0.025 m RMSE |

One run per cell. FRD axes alone are not enough, and the partial failure is
the worse one because it produces a trajectory. `check.sh --live`
replays a camera pitched 10° to keep the gate open.

**Without the shake**, six 10 m loops at 0.5–1.2 m/s all started, but only
after the walk had begun, so the first part was lost. An earlier rehearsal saw
smooth starts never initialize. Shake.

**Dynamic initialization** (`init_dyn_use: true`) gave the same start
time and error on those six loops, because the static initializer still fired first. With the
shipped `init_dyn_use: false`, the old `patches/0001` had no effect at all, so it is gone.

## Timing

OVSS wants a frame's mid-exposure time. librealsense's stamp is the start of
readout, half an exposure later. With auto-exposure the error changes from
frame to frame, so the estimator's single time offset cannot absorb it. The
old producer also paired each gyro sample with the last accelerometer reading,
up to 4 ms old, instead of interpolating.

| Stamps and accelerometer | 20 m loop, RMSE | 10 m line, scale error |
| --- | ---: | ---: |
| Old producer | 0.037 m (0.032 to 0.050) | +2.1% (+1.9 to +2.1) |
| Mid-exposure stamps only | 0.029 m (0.028 to 0.030) | +1.1% (+0.7 to +1.2) |
| Interpolation only | 0.038 m (0.034 to 0.040) | +1.7% (+1.4 to +1.7) |
| Both (now) | 0.025 m (0.025 to 0.028) | +0.8% (+0.3 to +1.2) |

This assumes exposure sweeping between 2 and 16 ms every 7 s. With a fixed
exposure the stamp error is constant and online calibration removes it. The
producer prints the first shift it applies; `--raw-timestamps` turns it off.

## Standing still

| 30 s still, one run each | Max drift |
| --- | ---: |
| Default | 14 m |
| `d455_vio --still` | 0.05 m |

Over 60 s the
[lab's rehearsal](https://github.com/parall3led/mavlink-wasm-demo/blob/main/docs/rehearsal.md)
saw 54–114 m without zero-velocity updates. It also saw them cost accuracy on
moving runs: 20 m loops closed to 1.7% instead of 0.37%.

## Calibrating from the recordings

Online calibration reports the camera-IMU transform and time offset it
converged to. Feeding that back repairs even another unit's calibration. Here
the true unit was 8°, 8 cm, 30 ms and 5% of focal length off:

| 20 m loops, calibration used | Gap, % of path | Calibration still moved by |
| --- | ---: | --- |
| Wrong one | 9.8% (3.5 to 14.2) | 6.9–8.5°, 3–16 cm, 24–34 ms |
| From pass 1 | 2.6% (2.0 to 3.0) | 2.3–3.2°, 15–16 cm, 0.5–0.9 ms |
| From pass 2 | 0.24% (0.23 to 0.49) | 0.2–0.3°, 1.4 cm, 0.3 ms |
| From pass 3 | 0.22% (0.21 to 0.63) | under 0.1°, 0.6 cm, 0.1 ms |

Repeat until it stops moving; one pass was not enough here.

## What a loop does not show

In the lab's rehearsal, 50 m loops came out 2.6–3.7% too large and still
closed to 0.5%. Measure scale separately, with a taped line or a stop on a
second mark. Its 50 m loops closed to 10–28 cm with a perfect calibration, so
the "sub-10 cm over 50 m" this repo used to promise was not realistic.

## IMU noise values

The IMU here is as noisy as RPNG measured a real D455 to be over 20 hours, the
measurement behind the `rs_d455` config. Each recording was replayed with three
IMU chains. Tupi VINS 0c7f1e0, eight seeds per route, medians with the range in
brackets, alignment without scale:

| White noise, random walk | 20 m loop, RMSE | 10 m line, scale error | 20 m, lens covered, RMSE |
| --- | ---: | ---: | ---: |
| As measured | 0.028 m (0.020 to 0.043) | +1.1% (+0.7 to +1.2) | 0.024 m (0.017 to 0.026) |
| x2, x10 (`rs_d455`) | 0.028 m (0.022 to 0.037) | +1.1% (+0.8 to +1.4) | 0.022 m (0.016 to 0.027) |
| x10, x100 | 0.040 m (0.025 to 0.065) | +2.2% (+1.6 to +2.7) | 0.049 m (0.027 to 0.054) |

- The usual margin costs nothing, and measuring a normal D455 gains nothing here.
- Too much margin does cost. Tupi reports the same from real recordings: with a
  further x5 / x10 over the `rs_d455` values, D455 runs diverged.
- The simulated IMU has no scale error, temperature drift or vibration, which is
  what the margin is for. This cannot show that the raw values are safe.
