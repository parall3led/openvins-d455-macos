#!/bin/bash
# Run on the USB host. Docker availability is diagnostic only.
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
  ""|--sudo-camera) ;;
  *) echo "Usage: $0 [--sudo-camera]" >&2; exit 2 ;;
esac
umask 077
mkdir -p build
log=$(mktemp "$PWD/build/tripod.XXXXXXXX")
echo "Hardware report: $log"
(
  trap 'rc=$?; echo "Tripod check exit: $rc"' EXIT
  date -u
  git rev-parse --short HEAD
  if [[ -z "${UPSTREAM_DIR:-}" ]]; then
    for checkout in "$PWD/upstream" "$PWD/../open_vins" "$HOME/Desktop/P-Z Labs/open_vins"; do
      if [[ -f "$checkout/ov_core/src/utils/sensor_stream.h" ]]; then
        export UPSTREAM_DIR="$checkout"
        break
      fi
    done
  fi
  export PYTHONDONTWRITEBYTECODE=1
  python="${PYTHON:-/usr/bin/python3}"
  "$python" -c 'import numpy'
  if command -v docker >/dev/null; then
    docker version --format 'Docker engine {{.Server.Version}}' || echo "Docker unavailable. Continuing on host."
  fi
  if [[ -z "${UPSTREAM_DIR:-}" || ! -f "$UPSTREAM_DIR/ov_core/src/utils/sensor_stream.h" ]]; then
    echo 'Set UPSTREAM_DIR to the OpenVINS checkout.'
    exit 2
  fi
  sdk="${REALSENSE_DIR:-$HOME/realsense_build/librealsense}"
  if [[ -f "$sdk/build/Release/librealsense2.dylib" ]]; then
    opts=("-DREALSENSE_DIR=$sdk")
    out=build/tripod-local
  else
    opts=("-DCMAKE_PREFIX_PATH=$(brew --prefix librealsense)")
    out=build/tripod-brew
  fi
  cmake -S d455_ovss_producer -B "$out" "-DOV_CORE_INCLUDE=$UPSTREAM_DIR/ov_core/src" "${opts[@]}"
  cmake --build "$out" --parallel 2
  args=(--ir)
  if [[ "${1:-}" == --sudo-camera ]]; then
    echo "Requesting administrator access for the 10-second camera capture only."
    /usr/bin/sudo -v
    args+=(--sudo-camera)
  fi
  "$python" tests/tripod.py "$PWD/$out/d455_ovss_producer" "${args[@]}"
) 2>&1 | tee "$log"
