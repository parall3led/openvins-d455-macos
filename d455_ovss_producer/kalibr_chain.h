// kalibr_chain.h -- camera/IMU geometry helpers and a Kalibr "camchain-imucam"
// writer for the D455 producer. Deliberately free of librealsense so it can be
// unit-tested anywhere; device_calib.h does the librealsense side.
//
// Conventions
//   Pose a_from_b maps a point from frame b into frame a: p_a = R * p_b + t.
//   librealsense rs2_extrinsics from X to Y is exactly Y_from_X, with the
//   rotation stored COLUMN-major (rotation[c * 3 + r] == R(r, c)).
//   Kalibr's T_cam_imu is cam_from_imu; T_cn_cnm1 is camN_from_camN-1.
//
// IMU frames
//   librealsense reports D4xx motion data already rotated into the depth /
//   IR-left optical axes: x right, y down, z forward. The zauberflote1
//   OpenVINS fork's static initializer only accepts a resting accelerometer
//   reading along the IMU's -z ("level" in a z-down body frame, as on PX4 /
//   VOXL), so an upright camera sits 90 degrees outside its 5 degree gate.
//   ImuFrame::Frd re-labels the axes as x forward, y right, z down; an
//   upright, level camera then reads specific force along -z. The producer
//   rotates the IMU samples it streams and the calibration it writes by the
//   same matrix, so they always agree.

#ifndef D455_KALIBR_CHAIN_H
#define D455_KALIBR_CHAIN_H

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace d455 {

struct Pose {
  double R[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  double t[3] = {0, 0, 0};
};

/// Pose from librealsense's rs2_extrinsics fields (column-major rotation).
inline Pose pose_from_rs(const float rotation[9], const float translation[3]) {
  Pose p;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c)
      p.R[r][c] = rotation[c * 3 + r];
    p.t[r] = translation[r];
  }
  return p;
}

/// a_from_c = a_from_b * b_from_c
inline Pose compose(const Pose &a_from_b, const Pose &b_from_c) {
  Pose out;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      double s = 0;
      for (int k = 0; k < 3; ++k)
        s += a_from_b.R[r][k] * b_from_c.R[k][c];
      out.R[r][c] = s;
    }
    double s = a_from_b.t[r];
    for (int k = 0; k < 3; ++k)
      s += a_from_b.R[r][k] * b_from_c.t[k];
    out.t[r] = s;
  }
  return out;
}

inline Pose inverse(const Pose &p) {
  Pose out;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      out.R[r][c] = p.R[c][r];
  for (int r = 0; r < 3; ++r) {
    double s = 0;
    for (int k = 0; k < 3; ++k)
      s -= out.R[r][k] * p.t[k];
    out.t[r] = s;
  }
  return out;
}

inline void rotate(const Pose &p, const double in[3], double out[3]) {
  for (int r = 0; r < 3; ++r)
    out[r] = p.R[r][0] * in[0] + p.R[r][1] * in[1] + p.R[r][2] * in[2];
}

enum class ImuFrame { Optical, Frd };

inline bool parse_imu_frame(const std::string &s, ImuFrame &out) {
  if (s == "optical")
    out = ImuFrame::Optical;
  else if (s == "frd")
    out = ImuFrame::Frd;
  else
    return false;
  return true;
}

inline const char *imu_frame_name(ImuFrame f) { return f == ImuFrame::Frd ? "frd" : "optical"; }

/// out_from_device: the rotation applied to every reported IMU vector.
inline Pose imu_out_from_device(ImuFrame f) {
  Pose p;
  if (f == ImuFrame::Frd) {
    // x_frd = z_opt (forward), y_frd = x_opt (right), z_frd = y_opt (down)
    const double M[3][3] = {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        p.R[r][c] = M[r][c];
  }
  return p;
}

struct CameraCalib {
  int width = 0, height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  double dist[4] = {0, 0, 0, 0};
  bool equidistant = false; // false: radtan (plumb_bob), true: equidistant (Kannala-Brandt 4)
  Pose cam_from_imu;        // Kalibr T_cam_imu, IMU in the streamed ImuFrame
  bool has_prev = false;    // whether cam_from_prev (T_cn_cnm1) applies
  Pose cam_from_prev;
  std::string rostopic;
};

namespace detail {
inline std::string num(double v) {
  if (v == 0.0 || std::fabs(v) < 5e-13)
    v = 0.0; // no "-0" and no 1e-17 float residue in the file
  char buf[40];
  std::snprintf(buf, sizeof buf, "%.10g", v);
  std::string s = buf;
  // Always a real for cv::FileStorage ("0" would be an integer node).
  if (s.find_first_of(".eEni") == std::string::npos)
    s += ".0";
  return s;
}
inline std::string matrix(const Pose &p, const char *indent) {
  std::string s;
  for (int r = 0; r < 3; ++r)
    s += std::string(indent) + "- [" + num(p.R[r][0]) + ", " + num(p.R[r][1]) + ", " + num(p.R[r][2]) + ", " +
         num(p.t[r]) + "]\n";
  s += std::string(indent) + "- [0.0, 0.0, 0.0, 1.0]\n";
  return s;
}
} // namespace detail

/// Kalibr camchain-imucam YAML that OpenVINS reads as relative_config_imucam.
/// `comment` lines (without '#') go under the %YAML directive. Kalibr itself
/// reads the file once the first line is dropped (PyYAML rejects "%YAML:1.0").
inline std::string kalibr_imucam_yaml(const std::vector<CameraCalib> &cams, const std::vector<std::string> &comment) {
  using detail::num;
  if (cams.empty())
    throw std::invalid_argument("kalibr_imucam_yaml: no cameras");
  std::string s = "%YAML:1.0\n";
  for (const auto &line : comment)
    s += "# " + line + "\n";
  for (size_t i = 0; i < cams.size(); ++i) {
    const CameraCalib &c = cams[i];
    if (c.width <= 0 || c.height <= 0 || !(c.fx > 0) || !(c.fy > 0))
      throw std::invalid_argument("kalibr_imucam_yaml: camera " + std::to_string(i) + " has no valid intrinsics");
    if ((i > 0) != c.has_prev)
      throw std::invalid_argument("kalibr_imucam_yaml: T_cn_cnm1 must be given for every camera after cam0");
    s += "cam" + std::to_string(i) + ":\n";
    s += "  T_cam_imu:\n" + detail::matrix(c.cam_from_imu, "    ");
    if (c.has_prev)
      s += "  T_cn_cnm1:\n" + detail::matrix(c.cam_from_prev, "    ");
    std::string overlaps;
    for (size_t j = 0; j < cams.size(); ++j)
      if (j != i)
        overlaps += (overlaps.empty() ? "" : ", ") + std::to_string(j);
    s += "  cam_overlaps: [" + overlaps + "]\n";
    s += "  camera_model: pinhole\n";
    s += "  distortion_coeffs: [" + num(c.dist[0]) + ", " + num(c.dist[1]) + ", " + num(c.dist[2]) + ", " +
         num(c.dist[3]) + "]\n";
    s += std::string("  distortion_model: ") + (c.equidistant ? "equidistant" : "radtan") + "\n";
    s += "  intrinsics: [" + num(c.fx) + ", " + num(c.fy) + ", " + num(c.cx) + ", " + num(c.cy) + "]\n";
    s += "  resolution: [" + std::to_string(c.width) + ", " + std::to_string(c.height) + "]\n";
    s += "  rostopic: " + (c.rostopic.empty() ? "/cam" + std::to_string(i) + "/image_raw" : c.rostopic) + "\n";
    s += "  timeshift_cam_imu: 0.0\n";
  }
  return s;
}

} // namespace d455

#endif // D455_KALIBR_CHAIN_H
