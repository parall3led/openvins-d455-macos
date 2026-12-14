// Geometry and YAML tests for kalibr_chain.h (no librealsense needed).
//   test_kalibr_chain GOLDEN.yaml           compare the stereo/frd chain
//   UPDATE_GOLDEN=1 test_kalibr_chain FILE  rewrite it
#include "d455_fixture.h"
#include "kalibr_chain.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>

using namespace d455;

#define CHECK(x)                                                                                                       \
  do {                                                                                                                 \
    if (!(x)) {                                                                                                        \
      std::cerr << "failed line " << __LINE__ << ": " << #x << "\n";                                                   \
      return EXIT_FAILURE;                                                                                             \
    }                                                                                                                  \
  } while (false)

static bool near(double a, double b, double tol = 1e-12) { return std::fabs(a - b) <= tol; }

static bool is_identity(const Pose &p, double tol = 1e-9) {
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c)
      if (!near(p.R[r][c], r == c ? 1.0 : 0.0, tol))
        return false;
    if (!near(p.t[r], 0.0, tol))
      return false;
  }
  return true;
}

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "usage: test_kalibr_chain GOLDEN.yaml\n";
    return EXIT_FAILURE;
  }

  // librealsense stores rotations column-major: Rz(+90 deg) is {0,1,0, -1,0,0, 0,0,1}.
  const float rz90[9] = {0, 1, 0, -1, 0, 0, 0, 0, 1};
  const float t[3] = {1, 2, 3};
  const Pose p = pose_from_rs(rz90, t);
  CHECK(p.R[0][1] == -1 && p.R[1][0] == 1 && p.R[2][2] == 1);
  double x_axis[3] = {1, 0, 0}, rotated[3];
  rotate(p, x_axis, rotated);
  CHECK(near(rotated[0], 0) && near(rotated[1], 1) && near(rotated[2], 0));

  // inverse / compose
  CHECK(is_identity(compose(p, inverse(p))));
  CHECK(is_identity(compose(inverse(p), p)));
  const Pose q = pose_from_rs(fixture::kImuFromIr1Rot, fixture::kImuFromIr1Trans);
  CHECK(is_identity(compose(inverse(q), q), 1e-6));

  // FRD relabeling: an upright camera at rest reads specific force along -y
  // (optical); in FRD that is -z. Optical forward is FRD +x, optical right is FRD +y.
  const Pose frd = imu_out_from_device(ImuFrame::Frd);
  const double upright[3] = {0, -9.81, 0}, forward[3] = {0, 0, 1}, right[3] = {1, 0, 0};
  double out[3];
  rotate(frd, upright, out);
  CHECK(near(out[0], 0) && near(out[1], 0) && near(out[2], -9.81));
  rotate(frd, forward, out);
  CHECK(near(out[0], 1) && near(out[1], 0) && near(out[2], 0));
  rotate(frd, right, out);
  CHECK(near(out[0], 0) && near(out[1], 1) && near(out[2], 0));
  CHECK(is_identity(imu_out_from_device(ImuFrame::Optical)));
  ImuFrame parsed;
  CHECK(parse_imu_frame("frd", parsed) && parsed == ImuFrame::Frd);
  CHECK(parse_imu_frame("optical", parsed) && parsed == ImuFrame::Optical);
  CHECK(!parse_imu_frame("flu", parsed) && !parse_imu_frame("FRD", parsed));

  // Whatever frame the IMU is streamed in, a vector measured by the device
  // must land on the same camera direction.
  const auto optical = fixture::expected_stereo(ImuFrame::Optical);
  const auto body = fixture::expected_stereo(ImuFrame::Frd);
  const double v_dev[3] = {0.3, -0.8, 0.5};
  double v_out[3], cam_a[3], cam_b[3];
  rotate(frd, v_dev, v_out);
  for (int i = 0; i < 2; ++i) {
    rotate(optical[i].cam_from_imu, v_dev, cam_a);
    rotate(body[i].cam_from_imu, v_out, cam_b);
    for (int k = 0; k < 3; ++k)
      CHECK(near(cam_a[k], cam_b[k], 1e-12));
    for (int k = 0; k < 3; ++k)
      CHECK(near(optical[i].cam_from_imu.t[k], body[i].cam_from_imu.t[k], 1e-15));
  }
  // cam1_from_imu == cam1_from_cam0 * cam0_from_imu
  const Pose chained = compose(body[1].cam_from_prev, body[0].cam_from_imu);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c)
      CHECK(near(chained.R[r][c], body[1].cam_from_imu.R[r][c], 1e-12));
    CHECK(near(chained.t[r], body[1].cam_from_imu.t[r], 1e-12));
  }

  // YAML validation
  auto missing_prev = body;
  missing_prev[1].has_prev = false;
  bool threw = false;
  try {
    kalibr_imucam_yaml(missing_prev, {});
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw);
  threw = false;
  try {
    kalibr_imucam_yaml({CameraCalib{}}, {});
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw);

  const std::string yaml =
      kalibr_imucam_yaml(body, {"Synthetic D455 stereo chain (tests/d455_fixture.h), IMU axes: frd"});
  CHECK(yaml.rfind("%YAML:1.0\n", 0) == 0);
  CHECK(yaml.find("-0,") == std::string::npos && yaml.find("-0]") == std::string::npos);
  if (const char *u = std::getenv("UPDATE_GOLDEN"); u && *u == '1') {
    std::ofstream(argv[1], std::ios::binary) << yaml;
    std::cerr << "wrote " << argv[1] << "\n";
    return EXIT_SUCCESS;
  }
  std::ifstream golden_in(argv[1], std::ios::binary);
  CHECK(golden_in.good());
  std::stringstream golden;
  golden << golden_in.rdbuf();
  if (golden.str() != yaml) {
    std::cerr << "chain differs from " << argv[1] << " (rerun with UPDATE_GOLDEN=1 if intended):\n" << yaml;
    return EXIT_FAILURE;
  }
  std::cout << "kalibr chain tests passed\n";
  return EXIT_SUCCESS;
}
