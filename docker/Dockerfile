# OpenVINS (zauberflote1 fork) + librealsense + D455 OVSS producer.
# Minimal Ubuntu, no ROS — the replay binary is ROS-free.
#
# Build (from repo root, with upstream open_vins + patches applied):
#   docker build -f docker/Dockerfile -t openvins-d455 .
# Run:
#   docker run --rm -it openvins-d455
# Live (Linux host only — macOS Docker can't pass USB): stereo IR with this
# device's own calibration, trajectory and estimator results under /tmp.
#   docker run --rm -it --privileged -v /dev:/dev -v /tmp:/tmp openvins-d455 d455_vio

FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive

# Build deps. Boost trimmed to the two components OpenVINS actually links —
# libboost-all-dev drags in ~400 MB of transitive packages we don't use.
RUN set -eux; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates curl \
      libeigen3-dev libopencv-dev libceres-dev libyaml-cpp-dev \
      libboost-system-dev libboost-filesystem-dev \
      libudev-dev libusb-1.0-0-dev libglfw3-dev libssl-dev; \
    rm -rf /var/lib/apt/lists/*

# librealsense from source — Intel's apt repo arm64 keys are broken and the
# arm64 debs are not reliably published. Source build works on both arches.
ARG LIBRS_TAG=v2.56.3
RUN set -eux; \
    git clone --depth 1 --branch ${LIBRS_TAG} \
      https://github.com/IntelRealSense/librealsense.git /tmp/librealsense; \
    cmake -S /tmp/librealsense -B /tmp/librealsense/build \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
      -DBUILD_WITH_CUDA=OFF -DBUILD_SHARED_LIBS=ON \
      -DBUILD_UNIT_TESTS=OFF; \
    cmake --build /tmp/librealsense/build -j"$(nproc)"; \
    cmake --install /tmp/librealsense/build; \
    ldconfig; \
    rm -rf /tmp/librealsense

WORKDIR /opt
COPY . /opt/openvins

RUN set -eux; \
    cmake -S /opt/openvins -B /opt/openvins/build \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_OV_EVAL=OFF -DOV_BUILD_ZSTUDIO=OFF -DOV_BUILD_CALIB=OFF \
      -DOV_CORE_BUILD_TESTS=OFF -DOV_INIT_BUILD_TESTS=OFF \
      -DOV_MSCKF_BUILD_TESTS=OFF -DENABLE_ROS=OFF; \
    cmake --build /opt/openvins/build -j"$(nproc)" --target ov_msckf_replay; \
    cmake -S /opt/openvins/tools/d455_ovss_producer \
          -B /opt/openvins/tools/d455_ovss_producer/build \
          -DCMAKE_BUILD_TYPE=Release; \
    cmake --build /opt/openvins/tools/d455_ovss_producer/build -j"$(nproc)"; \
    ln -sf /opt/openvins/build/ov_msckf/ov_msckf_replay /usr/local/bin/ov_msckf_replay; \
    ln -sf /opt/openvins/tools/d455_ovss_producer/build/d455_ovss_producer \
           /usr/local/bin/d455_ovss_producer; \
    ln -sf /opt/openvins/tools/d455_ovss_producer/d455_vio /usr/local/bin/d455_vio

# Non-root user for runtime; `video` group lets udev-mapped USB devices work
# when the container is launched with --device=/dev/bus/usb (Linux host).
RUN useradd -m -s /bin/bash -G video runner
USER runner
WORKDIR /opt/openvins
CMD ["/bin/bash"]
