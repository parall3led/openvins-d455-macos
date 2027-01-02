// device_calib.h against a librealsense software device that carries the
// fixture's intrinsics and extrinsics, registered the way a D455 registers
// them (IR-left -> IMU, IR-left -> IR-right). This exercises librealsense's
// own extrinsics graph and column-major layout, no camera needed.
#include "d455_fixture.h"
#include "device_calib.h"

#include <librealsense2/hpp/rs_internal.hpp>
#include <librealsense2/rs.hpp>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>

using namespace d455;

#define CHECK(x)                                                                                                       \
  do {                                                                                                                 \
    if (!(x)) {                                                                                                        \
      std::cerr << "failed line " << __LINE__ << ": " << #x << "\n";                                                   \
      return EXIT_FAILURE;                                                                                             \
    }                                                                                                                  \
  } while (false)

static rs2_extrinsics extr(const float rot[9], const float trans[3]) {
  rs2_extrinsics e;
  std::memcpy(e.rotation, rot, sizeof e.rotation);
  std::memcpy(e.translation, trans, sizeof e.translation);
  return e;
}

static bool same_calib(const CameraCalib &a, const CameraCalib &b) {
  const double tol = 2e-6; // librealsense composes and inverts in float
  bool ok = a.width == b.width && a.height == b.height && a.has_prev == b.has_prev &&
            a.equidistant == b.equidistant && std::fabs(a.fx - b.fx) < 1e-9 && std::fabs(a.fy - b.fy) < 1e-9 &&
            std::fabs(a.cx - b.cx) < 1e-9 && std::fabs(a.cy - b.cy) < 1e-9;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      ok = ok && std::fabs(a.cam_from_imu.R[r][c] - b.cam_from_imu.R[r][c]) < tol;
      if (a.has_prev)
        ok = ok && std::fabs(a.cam_from_prev.R[r][c] - b.cam_from_prev.R[r][c]) < tol;
    }
    ok = ok && std::fabs(a.cam_from_imu.t[r] - b.cam_from_imu.t[r]) < tol;
    if (a.has_prev)
      ok = ok && std::fabs(a.cam_from_prev.t[r] - b.cam_from_prev.t[r]) < tol;
  }
  for (int i = 0; i < 4; ++i)
    ok = ok && a.dist[i] == b.dist[i];
  return ok;
}

int main() {
  rs2::software_device dev;
  auto stereo_module = dev.add_sensor("Stereo Module");
  auto motion_module = dev.add_sensor("Motion Module");
  auto rgb_module = dev.add_sensor("RGB Camera");

  rs2_intrinsics ir{fixture::kWidth, fixture::kHeight, fixture::kPpx, fixture::kPpy, fixture::kFx, fixture::kFy,
                    RS2_DISTORTION_BROWN_CONRADY, {0, 0, 0, 0, 0}};
  auto ir1 = stereo_module
                 .add_video_stream({RS2_STREAM_INFRARED, 1, 0, fixture::kWidth, fixture::kHeight, fixture::kFps, 1,
                                    RS2_FORMAT_Y8, ir})
                 .as<rs2::video_stream_profile>();
  auto ir2 = stereo_module
                 .add_video_stream({RS2_STREAM_INFRARED, 2, 1, fixture::kWidth, fixture::kHeight, fixture::kFps, 1,
                                    RS2_FORMAT_Y8, ir})
                 .as<rs2::video_stream_profile>();
  rs2_motion_device_intrinsic imu_intr{};
  auto gyro = motion_module.add_motion_stream({RS2_STREAM_GYRO, 0, 2, 200, RS2_FORMAT_MOTION_XYZ32F, imu_intr});
  auto accel = motion_module.add_motion_stream({RS2_STREAM_ACCEL, 0, 3, 250, RS2_FORMAT_MOTION_XYZ32F, imu_intr});
  // D455 color: Inverse Brown-Conrady with real coefficients.
  rs2_intrinsics color{fixture::kWidth, fixture::kHeight, 420.f, 240.f, 416.f, 415.f,
                       RS2_DISTORTION_INVERSE_BROWN_CONRADY, {-0.05f, 0.06f, 0.0f, 0.0005f, -0.02f}};
  auto rgb = rgb_module
                 .add_video_stream({RS2_STREAM_COLOR, 0, 4, fixture::kWidth, fixture::kHeight, fixture::kFps, 3,
                                    RS2_FORMAT_BGR8, color})
                 .as<rs2::video_stream_profile>();

  const rs2_extrinsics imu_from_ir1 = extr(fixture::kImuFromIr1Rot, fixture::kImuFromIr1Trans);
  ir1.register_extrinsics_to(gyro, imu_from_ir1);
  ir1.register_extrinsics_to(accel, imu_from_ir1);
  ir1.register_extrinsics_to(ir2, extr(fixture::kIr2FromIr1Rot, fixture::kIr2FromIr1Trans));
  const float identity[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, zero[3] = {0, 0, 0};
  ir1.register_extrinsics_to(rgb, extr(identity, zero));

  for (ImuFrame frame : {ImuFrame::Optical, ImuFrame::Frd}) {
    const auto expected = fixture::expected_stereo(frame);
    const auto got = collect_calibration({ir1, ir2}, gyro, frame);
    CHECK(got.size() == 2);
    CHECK(same_calib(got[0], expected[0]));
    CHECK(same_calib(got[1], expected[1]));
    // accel and gyro share extrinsics
    CHECK(same_calib(collect_calibration({ir1, ir2}, accel, frame)[1], expected[1]));
    // mono IR-left is the first entry of the stereo chain
    const auto mono = collect_calibration({ir1}, gyro, frame);
    CHECK(mono.size() == 1 && same_calib(mono[0], expected[0]));
  }

  // Non-zero Inverse Brown-Conrady has no Kalibr equivalent: refuse, don't guess.
  bool threw = false;
  try {
    collect_calibration({rgb}, gyro, ImuFrame::Frd);
  } catch (const std::runtime_error &e) {
    threw = std::string(e.what()).find("Inverse Brown Conrady") != std::string::npos;
    if (!threw)
      std::cerr << "unexpected message: " << e.what() << "\n";
  }
  CHECK(threw);

  // Brown-Conrady is radtan, as long as k3 is zero; k3 is not dropped in silence.
  auto brown = color;
  brown.model = RS2_DISTORTION_BROWN_CONRADY;
  auto lens = [&](int index, const rs2_intrinsics &intr) {
    return camera_calib(rgb_module
                            .add_video_stream({RS2_STREAM_COLOR, index, 4 + index, fixture::kWidth, fixture::kHeight,
                                               fixture::kFps, 3, RS2_FORMAT_BGR8, intr})
                            .as<rs2::video_stream_profile>());
  };
  threw = false;
  try {
    lens(1, brown);
  } catch (const std::runtime_error &e) {
    threw = std::string(e.what()).find("k3") != std::string::npos;
  }
  CHECK(threw);
  brown.coeffs[4] = 0;
  const CameraCalib radtan = lens(2, brown);
  CHECK(!radtan.equidistant && radtan.dist[0] == brown.coeffs[0] && radtan.dist[3] == brown.coeffs[3]);

  // The written file round-trips through the same writer as the golden test.
  const std::string yaml = kalibr_imucam_yaml(collect_calibration({ir1, ir2}, gyro, ImuFrame::Frd), {"device test"});
  CHECK(yaml.find("cam1:\n  T_cam_imu:") != std::string::npos);
  CHECK(yaml.find("  T_cn_cnm1:") != std::string::npos);
  CHECK(yaml.find("distortion_model: radtan") != std::string::npos);
  std::cout << "device calibration tests passed\n";
  return EXIT_SUCCESS;
}
