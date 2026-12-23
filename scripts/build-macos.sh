#!/usr/bin/env bash
# build-macos.sh -- build everything natively on an Apple Silicon Mac. No VM,
# no Docker, no ROS.
#
#   ./scripts/build-macos.sh            camera bridge + OpenVINS -> native/bin
#   ./scripts/build-macos.sh --studio   also zstudio, the live viewer, with its
#                                       own camera bridge
#
# Then, with the D455 plugged in:
#   sudo native/bin/d455_vio
#
# Do not run this script with sudo. Re-run it after pulling; it only rebuilds
# what changed. Set REALSENSE_DIR to use a librealsense you built yourself.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
native="$root/native"
src="$native/open_vins"
studio=0
for arg in "$@"; do
  case $arg in
    --studio) studio=1 ;;
    -h|--help) sed -n '2,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p;}' "$0"; exit 0 ;;
    *) echo "build-macos: unknown option $arg" >&2; exit 2 ;;
  esac
done
[[ $(uname -s) == Darwin ]] || { echo "build-macos: this is for macOS; on Linux use docker/Dockerfile" >&2; exit 2; }
((EUID != 0)) || { echo "build-macos: run it without sudo; only the camera needs root" >&2; exit 2; }
command -v brew >/dev/null || { echo "build-macos: install Homebrew first: https://brew.sh" >&2; exit 2; }

packages=(cmake eigen opencv)
[[ -n ${REALSENSE_DIR:-} ]] || packages+=(librealsense)
for package in "${packages[@]}"; do
  brew list --versions "$package" >/dev/null 2>&1 || brew install "$package"
done
prefix="$(brew --prefix)"
jobs="$(sysctl -n hw.ncpu)"

mkdir -p "$native/bin"
"$root/scripts/apply.sh" "$src"

cmake -S "$src" -B "$native/build/openvins" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$prefix" \
  -DBUILD_OV_EVAL=OFF -DOV_BUILD_ZSTUDIO=OFF -DOV_BUILD_CALIB=OFF -DENABLE_ROS=OFF \
  -DCMAKE_DISABLE_FIND_PACKAGE_Boost=ON \
  -DOV_CORE_BUILD_TESTS=OFF -DOV_INIT_BUILD_TESTS=OFF -DOV_MSCKF_BUILD_TESTS=OFF
cmake --build "$native/build/openvins" --parallel "$jobs" --target ov_msckf_replay

cmake -S "$root/d455_ovss_producer" -B "$native/build/producer" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$prefix" -DOV_CORE_INCLUDE="$src/ov_core/src" \
  ${REALSENSE_DIR:+-DREALSENSE_DIR="$REALSENSE_DIR"}
cmake --build "$native/build/producer" --parallel "$jobs"

ln -sfn "$native/build/openvins/ov_msckf/ov_msckf_replay" "$native/bin/ov_msckf_replay"
ln -sfn "$native/build/producer/d455_ovss_producer" "$native/bin/d455_ovss_producer"
ln -sfn "$root/d455_ovss_producer/d455_vio" "$native/bin/d455_vio"
ln -sfn "$root/d455_ovss_producer/d455_check" "$native/bin/d455_check"
ln -sfn "$src/config" "$native/config"

if ((studio)); then
  # zstudio's own bridge (zstudio_d455_bridge) and Python packages stay under native/studio.
  cmake -S "$src" -B "$native/build/studio" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$prefix" \
    -DCMAKE_INSTALL_PREFIX="$native/studio" -DBUILD_TESTING=OFF \
    -DBUILD_OV_EVAL=OFF -DOV_BUILD_ZSTUDIO=ON -DOV_BUILD_CALIB=ON -DENABLE_ROS=OFF \
    -DOV_CORE_BUILD_TESTS=OFF -DOV_INIT_BUILD_TESTS=OFF -DOV_MSCKF_BUILD_TESTS=OFF
  cmake --build "$native/build/studio" --parallel "$jobs"
  cmake --install "$native/build/studio"
fi

echo
echo "Built. Plug in the D455 (USB 3), leave it at rest and check it, then run:"
echo "  sudo $native/bin/d455_check camera"
echo "  sudo $native/bin/d455_vio"
if ((studio)); then
  echo "Live viewer, in two terminals:"
  echo "  sudo $native/studio/bin/zstudio_d455_bridge"
  echo "  $native/studio/bin/zstudio --connect $native/studio/share/zstudio/config/d455_direct.json"
fi
