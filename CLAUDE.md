# Working on this repo

OpenVINS running live on a RealSense D455 on an Apple Silicon Mac, natively. Start with [README.md](README.md).
[docs/findings.md](docs/findings.md) holds the evidence and [NEXT_STEPS.md](NEXT_STEPS.md) the order of work.

## Rules
- **Native macOS only** on the Mac: no virtual machine, no Docker, no ROS. The Dockerfile is for Linux hosts.
- **Only the camera program runs as root.** The estimator and every file it writes belong to the user.
- The OpenVINS revision is pinned in `scripts/upstream.sh`. Change upstream code through `patches/`, never in a staged copy.
  Moving the pin is its own change, with the tests rerun.
- Edit the producer in `d455_ovss_producer/`. `scripts/apply.sh` copies it into OpenVINS, so edits made there are lost.
- The OVSS stream format is shared with [ovss-imu-cal](https://github.com/parall3led/ovss-imu-cal) and
  [mavlink-wasm-demo](https://github.com/parall3led/mavlink-wasm-demo). A format change has to work in all three.

## Checks
Needs Python 3.11+ with `numpy pytest rosbags opencv-python-headless matplotlib`, and CMake.

```bash
bash scripts/ci-stage.sh /tmp/open_vins                     # fetches the pinned upstream, applies the overlay twice
UPSTREAM_DIR=/tmp/open_vins python -m pytest -q tests       # stream format, calibration export, session checker
cmake -S supervisor -B /tmp/supervisor && cmake --build /tmp/supervisor && ctest --test-dir /tmp/supervisor
```

On the Mac, also run `./scripts/build-macos.sh`. It is the build users run, and nothing on Linux covers it.

## What counts as done
- A simulated or replayed stream is not a camera. Say "works on a D455" only after a recording from a real one.
- `NEXT_STEPS.md` marks steps *not yet run*. Remove that mark only after the hardware session, and put the numbers in `docs/findings.md`.
- End with what changed, which checks ran, and what was not tested.
- Commits are authored by the person you're working for, under their own GitHub account. Only Mark's go under parall3led.
  Before your first commit, `gh api user --jq .login` shows whose session this is. Set `git config user.name` and `user.email` to match.
  If you can't tell, ask. No co-author trailers.
