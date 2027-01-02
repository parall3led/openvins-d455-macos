// device_calib.h -- turn a RealSense device's own calibration into Kalibr
// camera entries (see kalibr_chain.h for conventions).
//
// Intrinsics come from the stream profiles. Camera-to-camera and
// camera-to-IMU transforms come from librealsense's extrinsics graph: the
// stereo pair is factory calibrated; the IMU pose is the device's IMU
// calibration if one was written, otherwise librealsense's CAD values. Either
// way it is a starting point that online calibration or Kalibr refines.

#ifndef D455_DEVICE_CALIB_H
#define D455_DEVICE_CALIB_H

#include "kalibr_chain.h"

#include <librealsense2/rs.hpp>

#include <stdexcept>
#include <string>
#include <vector>

namespace d455 {

/// Pinhole intrinsics in Kalibr terms, for the Kalibr chain and for the OVSS
/// camera record. Throws when librealsense's model has no exact radtan or
/// equidistant equivalent instead of writing a wrong one.
inline CameraCalib camera_calib(const rs2::video_stream_profile &profile) {
  const rs2_intrinsics in = profile.get_intrinsics();
  CameraCalib c;
  c.width = in.width;
  c.height = in.height;
  c.fx = in.fx;
  c.fy = in.fy;
  c.cx = in.ppx;
  c.cy = in.ppy;
  bool all_zero = true;
  for (float k : in.coeffs)
    all_zero = all_zero && k == 0.0f;
  const std::string what = std::string(profile.stream_name()) + " " + std::to_string(in.width) + "x" +
                           std::to_string(in.height) + " uses " + rs2_distortion_to_string(in.model);
  switch (in.model) {
  case RS2_DISTORTION_NONE:
  case RS2_DISTORTION_BROWN_CONRADY:
    if (in.coeffs[4] != 0.0f)
      throw std::runtime_error(what + " with k3 != 0; radtan holds k1 k2 p1 p2 only");
    for (int i = 0; i < 4; ++i)
      c.dist[i] = in.coeffs[i];
    break;
  case RS2_DISTORTION_KANNALA_BRANDT4:
    c.equidistant = true;
    for (int i = 0; i < 4; ++i)
      c.dist[i] = in.coeffs[i];
    break;
  default:
    // Inverse Brown-Conrady (D455 color) maps distorted -> undistorted; the
    // same coefficients are NOT a radtan model. Rectified streams are fine.
    if (!all_zero)
      throw std::runtime_error(what + " with non-zero coefficients, which is not a radtan model; "
                                      "stream infrared (--ir or --stereo) or calibrate with Kalibr");
  }
  return c;
}

/// One Kalibr entry per streamed camera, in stream order (cam0, cam1, ...).
/// `imu` is any motion profile (accel and gyro share extrinsics); `frame` must
/// be the frame the producer streams IMU samples in.
inline std::vector<CameraCalib> collect_calibration(const std::vector<rs2::video_stream_profile> &cams,
                                                    const rs2::stream_profile &imu, ImuFrame frame) {
  const Pose device_from_out = inverse(imu_out_from_device(frame));
  std::vector<CameraCalib> out;
  for (size_t i = 0; i < cams.size(); ++i) {
    CameraCalib c = camera_calib(cams[i]);
    const rs2_extrinsics cam_from_imu = imu.get_extrinsics_to(cams[i]);
    c.cam_from_imu = compose(pose_from_rs(cam_from_imu.rotation, cam_from_imu.translation), device_from_out);
    if (i > 0) {
      const rs2_extrinsics cur_from_prev = cams[i - 1].get_extrinsics_to(cams[i]);
      c.has_prev = true;
      c.cam_from_prev = pose_from_rs(cur_from_prev.rotation, cur_from_prev.translation);
    }
    out.push_back(c);
  }
  return out;
}

} // namespace d455

#endif // D455_DEVICE_CALIB_H
