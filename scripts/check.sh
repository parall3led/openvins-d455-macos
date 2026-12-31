#!/usr/bin/env bash
# check.sh -- every check this repo has, on your own machine. No camera needed.
#
#   ./scripts/check.sh            on a Mac, about as long as a build
#   ./scripts/check.sh --live     also whole runs through sudo, with a recorded
#                                 stream standing in for the camera (Mac only;
#                                 asks for your password)
#
# On Linux it runs what does not need a Mac, and lists what it left out.
# Everything it makes goes under native/check.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
work="$root/native/check"
live=0
for arg in "$@"; do
  case $arg in
    --live) live=1 ;;
    -h|--help) sed -n '2,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p;}' "$0"; exit 0 ;;
    *) echo "check: unknown option $arg" >&2; exit 2 ;;
  esac
done
((EUID != 0)) || [[ $(uname -s) != Darwin ]] || { echo "check: run it without sudo" >&2; exit 2; }
mkdir -p "$work"
cd "$root"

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

supervisor() { cmake -S supervisor -B "$work/supervisor" && cmake --build "$work/supervisor" && ctest --test-dir "$work/supervisor" --output-on-failure; }
check "navigation supervisor" supervisor

if [[ $(uname -s) == Darwin ]]; then
  check "native build" ./scripts/build-macos.sh
  options() {
    local bad status help
    help=$(native/bin/d455_ovss_producer --help 2>&1)
    for bad in --imu-only --seconds --stereo --imu-frame --write-calib --raw-timestamps --max-exposure; do
      [[ $help == *"$bad"* ]] || { echo "no $bad in --help"; return 1; }
    done
    for bad in "--bogus" "--no-imu --imu-only" "--seconds 0" "--ir --max-exposure 0" "--max-exposure 8"; do
      status=0; native/bin/d455_ovss_producer $bad || status=$?
      [[ $status -eq 2 ]] || { echo "$bad: exit $status"; return 1; }
    done
  }
  check "camera program options" options
  producer() {
    cmake -S d455_ovss_producer -B "$work/producer" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$(brew --prefix)" \
      -DOV_CORE_INCLUDE="$root/native/open_vins/ov_core/src" -DD455_BUILD_TESTS=ON &&
      cmake --build "$work/producer" --parallel && ctest --test-dir "$work/producer" --output-on-failure
  }
  check "calibration export and sample timing" producer
  if ((live)); then
    sudo -v
    PATH="$(dirname "$(command -v "$python")"):$PATH" check "live runs through sudo" \
      env UPSTREAM_DIR="$root/native/open_vins" bash tests/test_native_live.sh native/bin/d455_vio
  else
    skip "live runs through sudo" "add --live"
  fi
else
  skip "native build, camera program, live runs" "needs a Mac"
fi

echo
echo "${#passed[@]} passed${skipped[*]:+, ${#skipped[@]} skipped}. A real D455 is still a separate test."
