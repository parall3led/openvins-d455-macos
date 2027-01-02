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
```bash
./scripts/check.sh           # all of them; on a Mac that includes the build users run
./scripts/check.sh --live    # Mac only: also whole runs through sudo, with a stand-in for the camera
./scripts/check.sh --upstream   # also whether the patch still applies to the newest Tupi VINS
./scripts/install-hook.sh    # once per clone: every push then runs check.sh first
```

Nothing runs on GitHub by itself: both workflows are started by hand.

Needs Python 3.11+ and CMake. On Linux it says what it left out, and nothing there covers the Mac build.
The launcher runs under macOS's bash 3.2 and BSD tools: no `mapfile`, `${x,,}`, `declare -A` or GNU-only flags.

## What counts as done
- A simulated or replayed stream is not a camera. Say "works on a D455" only after a recording from a real one.
- `NEXT_STEPS.md` marks steps *not yet run*. Remove that mark only after the hardware session, and put the numbers in `docs/findings.md`.
- End with what changed, which checks ran, and what was not tested.
- Commits are authored by the person you're working for, under their own GitHub account. Only Mark's go under parall3led.
  Before your first commit, `gh api user --jq .login` shows whose session this is. Set `git config user.name` and `user.email` to match.
  If you can't tell, ask. No co-author trailers.
