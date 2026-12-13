// D455 -> OVSS v1 producer for ov_msckf_replay.
//
// Opens an Intel RealSense D455 at the SENSOR level (not the pipeline), so
// the motion sensor (gyro+accel) stays at its native rate (200 Hz / 100-400 Hz)
// instead of being throttled to the video sync rate. Converts the selected
// video frame to mono8 and emits an OVSS v1 binary stream on stdout.
//
// Why the per-sensor API: under QEMU USB passthrough on Apple Silicon, the
// pipeline's async callback (pipe.start(cfg, cb)) never fires for video
// frames -- only motion. The sync API (pipe.wait_for_frames / poll_for_frames)
// does deliver video but synchronises IMU to video rate, which is too slow for
// OpenVINS's static initializer to detect motion. Opening each sensor
// independently sidesteps both: video via the video sensor's start-with-callback
// path, motion via the motion sensor's start-with-callback path, each at native
// rate.
//
// Build: see CMakeLists.txt (links against realsense2).
// Usage: d455_ovss_producer [--ir] [--width W] [--height H] [--fps F]

#include <librealsense2/rs.hpp>

#include "utils/sensor_stream.h"

#include "timing.h"
#include <optional>
#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using ov_core::sensor_stream::SensorStreamWriter;
using ov_core::sensor_stream::StreamCamera;
using ov_core::sensor_stream::StreamFrame;
using ov_core::sensor_stream::StreamImu;
using ov_core::sensor_stream::StreamModel;

namespace {

std::atomic<bool> g_stop{false};
void on_sigint(int) { g_stop.store(true, std::memory_order_relaxed); }

double sec_from_hw_ms(double hw_ms) { return hw_ms * 1e-3; }

} // namespace

int main(int argc, char **argv) try {
  std::setvbuf(stderr, nullptr, _IOLBF, 0);
  if (const char *dbg = std::getenv("RS2_DEBUG"))
    if (*dbg == '1')
      rs2::log_to_console(RS2_LOG_SEVERITY_DEBUG);
  std::signal(SIGINT, on_sigint);
  std::signal(SIGTERM, on_sigint);

  int video_w = 848, video_h = 480, video_fps = 30;
  int gyro_fps = 200, accel_fps = 250;
  bool use_ir = false, stereo = false, centered = false;
  std::string preview_path; // if set, every Nth frame written as PGM for a live viewer
  size_t preview_every = 10;
  bool want_imu = true;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--ir")
      use_ir = true;
    else if (a == "--stereo-ir")
      stereo = centered = use_ir = true;
    else if (a == "--center-ir")
      centered = use_ir = true;
    else if (a == "--no-imu")
      want_imu = false;
    else if (a == "--preview" && i + 1 < argc && argv[i + 1][0] && argv[i + 1][0] != '-')
      preview_path = argv[++i];
    else if (a == "--width" || a == "--height" || a == "--fps" || a == "--preview-every") {
      const char *start = i + 1 < argc ? argv[++i] : "";
      const char *end = start + std::strlen(start);
      int value = 0;
      auto result = std::from_chars(start, end, value);
      if (result.ec != std::errc{} || result.ptr != end || value <= 0) {
        std::fprintf(stderr, "%s requires a positive integer\n", a.c_str());
        return 2;
      }
      if (a == "--width")
        video_w = value;
      else if (a == "--height")
        video_h = value;
      else if (a == "--fps")
        video_fps = value;
      else
        preview_every = static_cast<size_t>(value);
    } else if (a == "--help" || a == "-h") {
      std::fprintf(stderr,
                   "d455_ovss_producer [--ir] [--no-imu] [--width W] [--height H] [--fps F]\n"
                   "                   [--center-ir | --stereo-ir] [--preview PATH.pgm] [--preview-every N]\n");
      return 0;
    } else {
      std::fprintf(stderr, "Unknown option or missing value for %s (see --help)\n", a.c_str());
      return 2;
    }
  }

  // --- 1. Grab the device (full info populated) -------------------------
  rs2::context ctx;
  rs2::device dev;
  {
    std::fprintf(stderr, "d455_ovss_producer: waiting for a RealSense device...\n");
    // device_hub::wait_for_device blocks even after SIGINT or SIGTERM.
    while (!g_stop.load()) {
      auto devices = ctx.query_devices();
      if (devices.size() > 0) {
        dev = devices[0];
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    if (g_stop.load())
      return 0;
    for (int i = 0; i < 40 && !g_stop.load(); ++i) {
      try {
        if (dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER)) {
          const char *s = dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
          if (s && *s) {
            std::fprintf(stderr, "d455_ovss_producer: '%s' serial %s fw %s\n",
                         dev.get_info(RS2_CAMERA_INFO_NAME), s, dev.get_info(RS2_CAMERA_INFO_FIRMWARE_VERSION));
            break;
          }
        }
      } catch (const rs2::error &) {
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
  }

  if (g_stop.load())
    return 0;

  // --- 2. Find the sensors we need -------------------------------------
  rs2::sensor video_sensor, motion_sensor;
  rs2::stream_profile video_profile, right_profile, gyro_profile, accel_profile;
  const rs2_stream cam_stream = use_ir ? RS2_STREAM_INFRARED : RS2_STREAM_COLOR;
  const int cam_index = use_ir ? 1 : 0;
  const rs2_format cam_fmt = use_ir ? RS2_FORMAT_Y8 : RS2_FORMAT_BGR8;

  for (auto s : dev.query_sensors()) {
    for (auto p : s.get_stream_profiles()) {
      if (p.stream_type() == cam_stream && (p.stream_index() == cam_index || (stereo && p.stream_index() == 2)) && p.format() == cam_fmt &&
          p.fps() == video_fps) {
        auto vsp = p.as<rs2::video_stream_profile>();
        if (vsp && vsp.width() == video_w && vsp.height() == video_h) {
          video_sensor = s;
          (p.stream_index() == cam_index ? video_profile : right_profile) = p;
        }
      }
      if (p.stream_type() == RS2_STREAM_GYRO && p.format() == RS2_FORMAT_MOTION_XYZ32F && p.fps() == gyro_fps) {
        motion_sensor = s;
        gyro_profile = p;
      }
      if (p.stream_type() == RS2_STREAM_ACCEL && p.format() == RS2_FORMAT_MOTION_XYZ32F && p.fps() == accel_fps) {
        motion_sensor = s;
        accel_profile = p;
      }
    }
  }

  // Fallback: let any accel/gyro rate match if the exact rate isn't offered.
  if (want_imu && (!gyro_profile || !accel_profile)) {
    std::fprintf(stderr, "d455_ovss_producer: preferred IMU rates not offered, picking any\n");
    for (auto s : dev.query_sensors()) {
      for (auto p : s.get_stream_profiles()) {
        if (p.stream_type() == RS2_STREAM_GYRO && p.format() == RS2_FORMAT_MOTION_XYZ32F && !gyro_profile) {
          motion_sensor = s;
          gyro_profile = p;
        }
        if (p.stream_type() == RS2_STREAM_ACCEL && p.format() == RS2_FORMAT_MOTION_XYZ32F && !accel_profile) {
          motion_sensor = s;
          accel_profile = p;
        }
      }
    }
  }

  if (!video_profile || (stereo && !right_profile)) {
    std::fprintf(stderr, "d455_ovss_producer: no matching video profile (%s %dx%d@%d)\n",
                 stereo ? "IR-stereo" : use_ir ? "IR-left" : "color", video_w, video_h, video_fps);
    return 3;
  }
  if (want_imu && (!gyro_profile || !accel_profile)) {
    std::fprintf(stderr, "d455_ovss_producer: motion profiles missing (gyro=%d accel=%d)\n", (int)!!gyro_profile,
                 (int)!!accel_profile);
#ifdef __APPLE__
    std::fprintf(stderr, "Some macOS librealsense builds omit the D400 IMU. "
                         "Use Linux for camera + IMU, or --no-imu for video only.\n");
#endif
    return 4;
  }
  if (!want_imu) {
    std::fprintf(stderr, "d455_ovss_producer: --no-imu, skipping motion sensor\n");
  }

  // --- 3. Emit header + camera record BEFORE opening sensors ------------
  SensorStreamWriter writer(stdout);
  std::mutex out_mu;
  std::vector<rs2::stream_profile> profiles{video_profile};
  if (stereo) profiles.push_back(right_profile);
  for (size_t id = 0; id < profiles.size(); ++id) {
    auto vsp = profiles[id].as<rs2::video_stream_profile>();
    auto intr = vsp.get_intrinsics();
    StreamCamera c;
    c.cam = id;
    c.width = intr.width;
    c.height = intr.height;
    c.fx = intr.fx;
    c.fy = intr.fy;
    c.cx = intr.ppx;
    c.cy = intr.ppy;
    c.distortion.assign(intr.coeffs, intr.coeffs + 5);
    while (c.distortion.size() > 4 && c.distortion.back() == 0.0)
      c.distortion.pop_back();
    if (c.distortion.size() < 4)
      c.distortion.resize(4, 0.0);
    if (c.distortion.size() > 4)
      c.distortion.resize(4);
    c.model = (intr.model == RS2_DISTORTION_KANNALA_BRANDT4) ? StreamModel::Equidistant : StreamModel::Radtan;
    c.readout_s = 0.0;
    if (centered && want_imu) {
      auto ex = gyro_profile.get_extrinsics_to(profiles[id]);
      std::fprintf(stderr, "cam%zu factory K=[%g %g %g %g] gyro-to-camera rows (m):\n",
                   id, c.fx, c.fy, c.cx, c.cy);
      for (int r = 0; r < 3; ++r)
        std::fprintf(stderr, "  %g %g %g %g\n", ex.rotation[r], ex.rotation[r+3],
                     ex.rotation[r+6], ex.translation[r]);
    }
    c.name = id ? "d455_ir_right" : use_ir ? "d455_ir_left" : "d455_color";
    writer.camera(c);
    std::fflush(stdout);
    std::fprintf(stderr, "d455_ovss_producer: emitted camera (%dx%d fx=%.1f fy=%.1f model=%s)\n", c.width, c.height,
                 c.fx, c.fy, c.model == StreamModel::Equidistant ? "equidistant" : "radtan");
  }

  // --- 4. Open sensors with their own callbacks -------------------------
  d455::Motion motion;
  std::atomic<size_t> n_frames{0}, n_imu{0}, n_accel{0};
  std::atomic<bool> failed{false};
  std::optional<rs2_timestamp_domain> domain;
  auto check_clock = [&](const rs2::frame &f) {
    if (!centered) return;
    auto clock = f.get_frame_timestamp_domain();
    if (clock == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME || (domain && *domain != clock))
      throw std::runtime_error("arrival-time or inconsistent sensor clocks");
    domain = clock;
  };
  auto on_motion = [&](const rs2::frame &f) {
    if (g_stop.load()) return;
    try {
      auto mf = f.as<rs2::motion_frame>();
      if (!mf) return;
      auto v = mf.get_motion_data();
      bool accel = mf.get_profile().stream_type() == RS2_STREAM_ACCEL;
      std::lock_guard<std::mutex> lk(out_mu);
      check_clock(f);
      if (accel) ++n_accel;
      motion.push(accel, {sec_from_hw_ms(mf.get_timestamp()), {v.x, v.y, v.z}},
                  [&](const d455::Sample &g, const d455::Vec &a) {
        StreamImu s;
        s.t = g.t;
        for (int i = 0; i < 3; ++i) {
          s.w[i] = g.v[i];
          s.a[i] = a[i];
        }
        s.temperature_c = std::numeric_limits<double>::quiet_NaN();
        writer.imu(s);
        ++n_imu;
      });
    } catch (const std::exception &e) {
      std::fprintf(stderr, "motion error: %s\n", e.what());
      failed = g_stop = true;
    }
  };

  d455::Stereo<StreamFrame> pairs;
  double last_frame = -INFINITY;
  auto process_video = [&](const rs2::frame &f) {
    if (g_stop.load())
      return;
    auto vf = f.as<rs2::video_frame>();
    if (!vf)
      return;
    const int w = vf.get_width();
    const int h = vf.get_height();
    const int stride = vf.get_stride_in_bytes();
    const double t = sec_from_hw_ms(vf.get_timestamp());
    StreamFrame frame;
    frame.cam = stereo && vf.get_profile().stream_index() == 2;
    frame.t = t;
    if (centered) {
      if (!vf.supports_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP) ||
          !vf.supports_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP))
        throw std::runtime_error("missing IR exposure timestamp metadata");
      frame.t = d455::center(t, vf.get_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP),
                            vf.get_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP));
    }
    frame.exposure_s = 0.f;
    frame.sync_ns = -1;
    frame.width = w;
    frame.height = h;
    frame.pixels.resize(static_cast<size_t>(w) * static_cast<size_t>(h));
    const uint8_t *src = static_cast<const uint8_t *>(vf.get_data());
    if (use_ir) {
      for (int y = 0; y < h; ++y)
        std::memcpy(frame.pixels.data() + y * w, src + y * stride, w);
    } else {
      for (int y = 0; y < h; ++y) {
        const uint8_t *row = src + y * stride;
        uint8_t *dst = frame.pixels.data() + y * w;
        for (int x = 0; x < w; ++x) {
          const uint8_t b = row[3 * x + 0];
          const uint8_t g = row[3 * x + 1];
          const uint8_t r = row[3 * x + 2];
          dst[x] = static_cast<uint8_t>((2449 * r + 4809 * g + 934 * b + 4096) >> 13);
        }
      }
    }
    if (vf.supports_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE)) {
      auto us = vf.get_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE);
      if (us > 0)
        frame.exposure_s = static_cast<float>(us * 1e-6);
    }
    std::lock_guard<std::mutex> lk(out_mu);
    check_clock(f);
    std::optional<StreamFrame> right;
    if (stereo) {
      right = pairs.pair(frame);
      if (!right) return;
    }
    if (centered && !(frame.t > last_frame))
      throw std::runtime_error("nonmonotonic IR timestamp");
    last_frame = frame.t;
    if (centered && !n_frames.load())
      std::fprintf(stderr, "IR exposure correction %.3f ms\n", (frame.t - t) * 1000);
    {
      writer.frame(frame);
      if (right) writer.frame(*right);
      // fetch_add returns the value *before* the add, so frame 0 hits
      // frame_idx==0 → preview on the first frame, every N thereafter,
      // with no TOCTOU between the read and the increment.
      const size_t frame_idx = n_frames.fetch_add(1);
      if (!preview_path.empty() && (frame_idx % preview_every == 0)) {
        std::string tmp = preview_path + ".tmp";
        if (FILE *fp = std::fopen(tmp.c_str(), "wb")) {
          std::fprintf(fp, "P5\n%d %d\n255\n", w, h);
          std::fwrite(frame.pixels.data(), 1, frame.pixels.size(), fp);
          std::fclose(fp);
          std::rename(tmp.c_str(), preview_path.c_str());
        }
      }
    }
  };
  auto on_video = [&](const rs2::frame &f) {
    try {
      process_video(f);
    } catch (const std::exception &e) {
      std::fprintf(stderr, "video error: %s\n", e.what());
      failed = g_stop = true;
    }
  };

  if (want_imu) {
    try {
      motion_sensor.open({gyro_profile, accel_profile});
      motion_sensor.start(on_motion);
      std::fprintf(stderr, "d455_ovss_producer: motion sensor started (gyro=%d Hz, accel=%d Hz)\n", gyro_profile.fps(),
                   accel_profile.fps());
    } catch (const rs2::error &e) {
      std::fprintf(stderr, "d455_ovss_producer: motion start failed: %s\n", e.what());
      return 5;
    }
  }

  try {
    video_sensor.open(profiles);
    video_sensor.start(on_video);
    std::fprintf(stderr, "d455_ovss_producer: video sensor started (%s %dx%d@%d)\n",
                 use_ir ? "IR-left" : "color", video_w, video_h, video_fps);
  } catch (const rs2::error &e) {
    std::fprintf(stderr, "d455_ovss_producer: video start failed: %s\n", e.what());
    if (want_imu) {
      motion_sensor.stop();
      motion_sensor.close();
    }
    return 6;
  }

  std::fprintf(stderr, "d455_ovss_producer: streaming. Ctrl-C to stop.\n");

  auto last_stat = std::chrono::steady_clock::now();
  while (!g_stop.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::seconds>(now - last_stat).count() >= 2) {
      std::fprintf(stderr, "d455_ovss_producer: frames=%zu imu=%zu accel=%zu\n", n_frames.load(), n_imu.load(),
                   n_accel.load());
      last_stat = now;
    }
  }

  try {
    video_sensor.stop();
    video_sensor.close();
  } catch (...) {
  }
  if (want_imu) {
    try {
      motion_sensor.stop();
      motion_sensor.close();
    } catch (...) {
    }
  }
  try {
    std::lock_guard<std::mutex> lk(out_mu);
    writer.end();
  } catch (...) {
  }
  std::fprintf(stderr, "unpaired IR=%zu dropped gyro=%zu pending gyro=%zu\n",
               pairs.unmatched(), motion.dropped, motion.pending());
  if (failed || (centered && !n_frames.load())) return 7;
  std::fprintf(stderr, "d455_ovss_producer: clean shutdown (frames=%zu imu=%zu accel=%zu)\n", n_frames.load(),
               n_imu.load(), n_accel.load());
  return 0;
} catch (const std::exception &e) {
  std::fprintf(stderr, "d455_ovss_producer: %s\n", e.what());
  return 8;
}
