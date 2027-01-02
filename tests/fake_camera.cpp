// The camera program, unchanged, on a librealsense software device: everything
// but USB and the sensors. test_producer.py runs it; FAKE_CAMERA says what is
// plugged in:
//   d455    the fixture's IR pair, a color camera and an IMU (the default)
//   late    the same, one second after the start
//   busy    the same, but it cannot be opened in the first second
//   none    nothing
// A real camera on the same machine is never opened.
#include <librealsense2/h/rs_device.h>
#include <librealsense2/h/rs_sensor.h>

// librealsense's list of devices, as the program sees it, comes from here. A real
// sensor that has stopped sends nothing more; a software one needs help with that.
static int cameras_seen(const rs2_device_list *list, rs2_error **error);
static rs2_device *open_camera(const rs2_device_list *list, int index, rs2_error **error);
static void stop_sensor(const rs2_sensor *sensor, rs2_error **error);
#define rs2_get_device_count cameras_seen
#define rs2_create_device open_camera
#define rs2_stop stop_sensor
#define main camera_program
#include "../d455_ovss_producer/d455_ovss_producer.cpp"
#undef main
#undef rs2_stop
#undef rs2_create_device
#undef rs2_get_device_count

#include "d455_fixture.h"

#include <librealsense2/hpp/rs_internal.hpp>

namespace {

const auto g_start = std::chrono::steady_clock::now();
std::atomic<bool> g_over{false};
std::thread g_camera;
std::mutex g_sending;

bool plugged_in(const char *what) {
  const char *set = std::getenv("FAKE_CAMERA");
  return std::string(set ? set : "d455") == what;
}
bool first_second() { return std::chrono::steady_clock::now() - g_start < std::chrono::seconds(1); }

rs2_extrinsics extrinsics(const float rotation[9], const float translation[3]) {
  rs2_extrinsics e;
  std::memcpy(e.rotation, rotation, sizeof e.rotation);
  std::memcpy(e.translation, translation, sizeof e.translation);
  return e;
}

/// A D455 that starts sending at once, in real time. Returns its device, which
/// the program then owns. Frame n of camera k (IR-left, IR-right, color) is filled
/// with 10 k + n % 10; stamps start at 1 s; exposures are 8 ms, so that
/// mid-exposure is 4 ms before the stamp.
rs2_device *start_camera() {
  constexpr int w = fixture::kWidth, h = fixture::kHeight, fps = fixture::kFps;
  const rs2_intrinsics ir{w, h, fixture::kPpx, fixture::kPpy, fixture::kFx, fixture::kFy,
                          RS2_DISTORTION_BROWN_CONRADY, {0, 0, 0, 0, 0}};
  const rs2_intrinsics color{w, h, 420.f, 240.f, 416.f, 415.f,
                             RS2_DISTORTION_INVERSE_BROWN_CONRADY, {-0.05f, 0.06f, 0.f, 0.0005f, -0.02f}};
  const rs2_motion_device_intrinsic no_bias{};

  rs2::software_device dev([](rs2_device *) {});
  dev.register_info(RS2_CAMERA_INFO_NAME, "Fake D455");
  dev.register_info(RS2_CAMERA_INFO_SERIAL_NUMBER, "000000000455");
  dev.register_info(RS2_CAMERA_INFO_FIRMWARE_VERSION, "0");
  auto stereo_module = dev.add_sensor("Stereo Module");
  auto rgb_module = dev.add_sensor("RGB Camera");
  auto motion_module = dev.add_sensor("Motion Module");
  auto left = stereo_module.add_video_stream({RS2_STREAM_INFRARED, 1, 0, w, h, fps, 1, RS2_FORMAT_Y8, ir});
  auto right = stereo_module.add_video_stream({RS2_STREAM_INFRARED, 2, 1, w, h, fps, 1, RS2_FORMAT_Y8, ir});
  auto rgb = rgb_module.add_video_stream({RS2_STREAM_COLOR, 0, 2, w, h, fps, 3, RS2_FORMAT_BGR8, color});
  auto gyro = motion_module.add_motion_stream({RS2_STREAM_GYRO, 0, 3, 200, RS2_FORMAT_MOTION_XYZ32F, no_bias});
  auto accel = motion_module.add_motion_stream({RS2_STREAM_ACCEL, 0, 4, 250, RS2_FORMAT_MOTION_XYZ32F, no_bias});
  const auto imu_from_left = extrinsics(fixture::kImuFromIr1Rot, fixture::kImuFromIr1Trans);
  left.register_extrinsics_to(gyro, imu_from_left);
  left.register_extrinsics_to(accel, imu_from_left);
  left.register_extrinsics_to(right, extrinsics(fixture::kIr2FromIr1Rot, fixture::kIr2FromIr1Trans));

  g_camera = std::thread([=]() mutable {
    constexpr auto domain = RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME;
    auto view = [&](rs2::software_sensor &sensor, const rs2::stream_profile &profile, int k, int bytes, int n) {
      const double stamp = 1000 + n * 1000.0 / fps; // ms
      const size_t size = static_cast<size_t>(w) * h * bytes;
      auto *pixels = new uint8_t[size];
      std::memset(pixels, 10 * k + n % 10, size);
      sensor.set_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE, 8000);
      sensor.set_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP, std::llround(stamp * 1000));
      sensor.set_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP, std::llround(stamp * 1000) - 4000);
      sensor.on_video_frame({pixels, [](void *p) { delete[] static_cast<uint8_t *>(p); }, w * bytes, bytes, stamp,
                             domain, n, profile.get(), 0.f});
    };
    auto motion = [&](const rs2::stream_profile &profile, double stamp, int n, float x, float y, float z) {
      motion_module.on_motion_frame({new float[3]{x, y, z}, [](void *p) { delete[] static_cast<float *>(p); }, stamp,
                                     domain, n, profile.get()});
    };
    int frames = 0, gyros = 0, accels = 0;
    for (double now = 0; !g_over.load(); now += 20) { // ms
      std::unique_lock<std::mutex> sending(g_sending);
      for (; accels * 4.0 <= now; ++accels)
        motion(accel, 1000 + accels * 4.0, accels, 0.f, -9.81f, 0.f); // upright, in the camera's own axes
      for (; gyros * 5.0 <= now; ++gyros)
        motion(gyro, 1000 + gyros * 5.0, gyros, 0.1f, 0.2f, 0.3f);
      for (; frames * 1000.0 / fps <= now; ++frames) {
        view(stereo_module, left, 0, 1, frames);
        view(stereo_module, right, 1, 1, frames);
        view(rgb_module, rgb, 2, 3, frames);
      }
      sending.unlock();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  return static_cast<std::shared_ptr<rs2_device>>(dev).get();
}

} // namespace

static int cameras_seen(const rs2_device_list *, rs2_error **) {
  return plugged_in("none") || (plugged_in("late") && first_second()) ? 0 : 1;
}

static rs2_device *open_camera(const rs2_device_list *list, int, rs2_error **error) {
  if (plugged_in("busy") && first_second())
    return rs2_create_device(list, 1000, error); // librealsense's own error, for want of a better one
  return start_camera();
}

static void stop_sensor(const rs2_sensor *sensor, rs2_error **error) {
  std::lock_guard<std::mutex> sending(g_sending);
  rs2_stop(sensor, error);
}

int main(int argc, char **argv) {
  const int status = camera_program(argc, argv);
  g_over.store(true);
  if (g_camera.joinable())
    g_camera.join();
  return status;
}
