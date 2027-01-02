#!/usr/bin/env bash
# check.sh -- every check this repo has, on your own machine. No camera needed.
#
#   ./scripts/check.sh            on a Mac, about as long as a build
#   ./scripts/check.sh --live     also whole runs through sudo, with a recorded
#                                 stream standing in for the camera (Mac only;
#                                 asks for your password)
#   ./scripts/check.sh --upstream also whether the patches still apply to the
#                                 newest OpenVINS, not just the pinned one
#
# Nothing runs on GitHub by itself: scripts/install-hook.sh makes every push from
# this clone run this first.
#
# On Linux it runs what does not need a Mac, and lists what it left out. With
# librealsense installed (or REALSENSE_DIR set) that includes the camera program.
# Everything it makes goes under native/check.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
work="$root/native/check"
live=0 upstream=0
for arg in "$@"; do
  case $arg in
    --live) live=1 ;;
    --upstream) upstream=1 ;;
    -h|--help) sed -n '2,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p;}' "$0"; exit 0 ;;
    *) echo "check: unknown option $arg" >&2; exit 2 ;;
  esac
done
((EUID != 0)) || [[ $(uname -s) != Darwin ]] || { echo "check: run it without sudo" >&2; exit 2; }
mkdir -p "$work"
cd "$root"
# In a hook, git points these at this repo; staging OpenVINS would then work on it.
while read -r name; do unset "$name"; done < <(git rev-parse --local-env-vars)

passed=() skipped=()
check() {  # name, command...
  local name=$1; shift
  if "$@" >"$work/log" 2>&1; then
    passed+=("$name"); echo "ok    $name"
  else
    echo "FAIL  $name" >&2
    tail -n 40 "$work/log" >&2
    exit 1
  fi
}
skip() { skipped+=("$1"); echo "skip  $1 ($2)"; }

syntax() { local f; for f in scripts/*.sh tests/*.sh d455_ovss_producer/d455_vio; do bash -n "$f" || return; done; }
check "shell syntax, bash ${BASH_VERSION%%(*}" syntax

# The tests' packages, kept apart from yours. Uses what python3 has if that is enough.
needs='import cv2, matplotlib, numpy, pytest, rosbags'
python=python3
if ! python3 -c "$needs" 2>/dev/null; then
  python="$work/venv/bin/python"
  packages() { python3 -m venv "$work/venv" && "$python" -m pip install -q numpy pytest rosbags opencv-python-headless matplotlib; }
  "$python" -c "$needs" 2>/dev/null || check "Python packages" packages
fi

check "pinned OpenVINS and patches" bash scripts/ci-stage.sh "$work/open_vins"
check "Python and launcher tests" env UPSTREAM_DIR="$work/open_vins" "$python" -m pytest -q tests

cpp() { cmake -S tests -B "$work/tests" && cmake --build "$work/tests" && ctest --test-dir "$work/tests" --output-on-failure; }
check "calibration, timing and camera wait" cpp

supervisor() { cmake -S supervisor -B "$work/supervisor" && cmake --build "$work/supervisor" && ctest --test-dir "$work/supervisor" --output-on-failure; }
check "navigation supervisor" supervisor

mac=0 realsense=0 program="$work/producer/d455_ovss_producer" prefix=()
if [[ $(uname -s) == Darwin ]]; then
  mac=1 realsense=1 program=native/bin/d455_ovss_producer prefix=(-DCMAKE_PREFIX_PATH="$(brew --prefix)")
  check "native build" ./scripts/build-macos.sh
elif [[ -n ${REALSENSE_DIR:-} ]] || pkg-config --exists realsense2 2>/dev/null; then
  realsense=1
fi

if ((realsense)); then
  producer() {
    cmake -S d455_ovss_producer -B "$work/producer" -DCMAKE_BUILD_TYPE=Release ${prefix[@]+"${prefix[@]}"} \
      ${REALSENSE_DIR:+-DREALSENSE_DIR="$REALSENSE_DIR"} \
      -DOV_CORE_INCLUDE="$work/open_vins/ov_core/src" -DD455_BUILD_TESTS=ON &&
      cmake --build "$work/producer" --parallel && ctest --test-dir "$work/producer" --output-on-failure
  }
  check "camera program and calibration export" producer
  options() {
    local bad status help
    help=$("$program" --help 2>&1)
    for bad in --imu-only --seconds --stereo --imu-frame --write-calib --raw-timestamps --max-exposure --wait --uncalibrated; do
      [[ $help == *"$bad"* ]] || { echo "no $bad in --help"; return 1; }
    done
    for bad in "--bogus" "--no-imu --imu-only" "--seconds 0" "--ir --max-exposure 0" "--max-exposure 8" "--wait" "--wait soon"; do
      status=0
      # shellcheck disable=SC2086  # several options in one string
      "$program" $bad || status=$?
      [[ $status -eq 2 ]] || { echo "$bad: exit $status"; return 1; }
    done
  }
  check "camera program options" options
  check "camera program on a software camera" env UPSTREAM_DIR="$work/open_vins" \
    FAKE_CAMERA_PROGRAM="$work/producer/fake_camera" "$python" -m pytest -q tests/test_producer.py
else
  # Not built, so not run either; but a typing mistake must not wait for a Mac.
  compiles() {
    local tag file headers
    tag=$(sed -n 's/^ARG LIBRS_TAG=//p' docker/Dockerfile)
    headers="$work/librealsense-$tag"
    if [[ ! -f $headers/include/librealsense2/rs.hpp ]]; then
      rm -rf "$headers"
      git clone -q --depth 1 --branch "$tag" --filter=blob:none --sparse https://github.com/IntelRealSense/librealsense.git "$headers" &&
        git -C "$headers" sparse-checkout set include || return
    fi
    for file in d455_ovss_producer/d455_ovss_producer.cpp tests/fake_camera.cpp tests/test_device_calib.cpp; do
      "${CXX:-c++}" -std=c++17 -fsyntax-only -Wall -Wextra -Id455_ovss_producer -Itests \
        -I"$work/open_vins/ov_core/src" -isystem "$headers/include" "$file" || return
    done
  }
  check "camera program compiles (not linked, not run)" compiles
  skip "camera program" "needs librealsense, which a Mac has after build-macos.sh"
fi

if ((mac && live)); then
  sudo -v
  PATH="$(dirname "$(command -v "$python")"):$PATH" check "live runs through sudo" \
    env UPSTREAM_DIR="$root/native/open_vins" bash tests/test_native_live.sh native/bin/d455_vio
elif ((mac)); then
  skip "live runs through sudo" "add --live"
else
  skip "native build, live runs" "needs a Mac"
fi

if ((upstream)); then
  check "patches on the newest OpenVINS" bash scripts/ci-stage.sh "$work/open_vins_newest" master
fi

echo
echo "${#passed[@]} passed${skipped[*]:+, ${#skipped[@]} skipped}. A real D455 is still a separate test."
if [[ -n $(git status --porcelain) ]]; then
  echo "Note: some files are not committed, so this is not exactly what a push would send:" >&2
  git status --short >&2
fi
