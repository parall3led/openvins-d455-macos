# OpenVINS (zauberflote1 fork) + librealsense + D455 OVSS producer.
# Minimal Ubuntu, no ROS — the replay binary is ROS-free.
#
# Build:  docker build -t openvins-d455 .
# Run:    docker run --rm -it openvins-d455
# Live (Linux host only, macOS Docker can't pass USB):
#   docker run --rm -it --privileged -v /dev:/dev -v /tmp:/tmp openvins-d455 \
#     bash -c 'd455_ovss_producer | ov_msckf_replay /opt/openvins/config/rs_d455/estimator_config.yaml --tum /tmp/d455_traj.tum'

FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates curl \
      libeigen3-dev libopencv-dev libboost-all-dev libceres-dev libyaml-cpp-dev \
      libudev-dev libusb-1.0-0-dev libglfw3-dev libssl-dev \
    && rm -rf /var/lib/apt/lists/*

# librealsense from source — Intel's apt repo arm64 keys are broken and the
# arm64 debs are not reliably published. Source build works on both arches.
ARG LIBRS_TAG=v2.56.3
RUN git clone --depth 1 --branch ${LIBRS_TAG} https://github.com/IntelRealSense/librealsense.git /tmp/librealsense \
    && cd /tmp/librealsense && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=false \
         -DBUILD_GRAPHICAL_EXAMPLES=false -DBUILD_WITH_CUDA=false \
         -DBUILD_SHARED_LIBS=true -DBUILD_UNIT_TESTS=false \
    && make -j2 && make install && ldconfig \
    && rm -rf /tmp/librealsense

WORKDIR /opt
COPY . /opt/openvins

RUN cd /opt/openvins && rm -rf build && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release \
         -DBUILD_OV_EVAL=OFF -DOV_BUILD_ZSTUDIO=OFF -DOV_BUILD_CALIB=OFF \
         -DOV_CORE_BUILD_TESTS=OFF -DOV_INIT_BUILD_TESTS=OFF -DOV_MSCKF_BUILD_TESTS=OFF \
         -DENABLE_ROS=OFF \
    && make -j2 ov_msckf_replay \
    && cd /opt/openvins/tools/d455_ovss_producer && rm -rf build && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2 \
    && ln -sf /opt/openvins/build/ov_msckf/ov_msckf_replay /usr/local/bin/ov_msckf_replay \
    && ln -sf /opt/openvins/tools/d455_ovss_producer/build/d455_ovss_producer /usr/local/bin/d455_ovss_producer

WORKDIR /opt/openvins
CMD ["/bin/bash"]
