// Synthetic D455 geometry shared by the calibration tests. The numbers are
// D455-like (848x480 IR, 95 mm baseline, librealsense's CAD IMU offset) with a
// few degrees of rotation added so a transposed or inverted rotation fails.
#pragma once

#include "kalibr_chain.h"

namespace fixture {

constexpr int kWidth = 848, kHeight = 480, kFps = 30;
constexpr float kFx = 425.75f, kFy = 425.5f, kPpx = 423.5f, kPpy = 241.25f;

// librealsense rs2_extrinsics layout: rotation column-major, translation in m.
// imu_from_ir1 is what a D455 registers as depth -> IMU.
constexpr float kImuFromIr1Rot[9] = {0.999238610f,  0.034894180f,  0.017452406f, -0.035050374f, 0.999347448f,
                                     0.008725206f,  -0.017136559f, -0.009330276f, 0.999809623f};
constexpr float kImuFromIr1Trans[3] = {-0.03022f, 0.0074f, 0.01602f};
constexpr float kIr2FromIr1Rot[9] = {0.999992371f, 0.001745318f, -0.003490651f, -0.001754461f, 0.999995053f,
                                     -0.002617975f, 0.003486065f, 0.002624079f, 0.999990463f};
constexpr float kIr2FromIr1Trans[3] = {-0.0950f, 0.0002f, -0.0001f};

inline d455::CameraCalib ir_intrinsics() {
  d455::CameraCalib c;
  c.width = kWidth;
  c.height = kHeight;
  c.fx = kFx;
  c.fy = kFy;
  c.cx = kPpx;
  c.cy = kPpy;
  return c;
}

/// The stereo chain computed in double precision without librealsense.
inline std::vector<d455::CameraCalib> expected_stereo(d455::ImuFrame frame) {
  using namespace d455;
  const Pose ir1_from_imu_dev = inverse(pose_from_rs(kImuFromIr1Rot, kImuFromIr1Trans));
  const Pose ir2_from_ir1 = pose_from_rs(kIr2FromIr1Rot, kIr2FromIr1Trans);
  const Pose dev_from_out = inverse(imu_out_from_device(frame));
  CameraCalib left = ir_intrinsics(), right = ir_intrinsics();
  left.cam_from_imu = compose(ir1_from_imu_dev, dev_from_out);
  right.cam_from_imu = compose(compose(ir2_from_ir1, ir1_from_imu_dev), dev_from_out);
  right.has_prev = true;
  right.cam_from_prev = ir2_from_ir1;
  return {left, right};
}

} // namespace fixture
