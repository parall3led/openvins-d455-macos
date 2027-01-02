// D455 -> OVSS v1 producer for ov_msckf_replay.
//
// Opens an Intel RealSense D455 at the SENSOR level (not the pipeline), so
// the motion sensor (gyro+accel) stays at its native rate (200 Hz / 100-400 Hz)
// instead of being throttled to the video sync rate. Converts the selected
// video frame to mono8 and emits an OVSS v1 binary stream on stdout.
//
// Why the per-sensor API: librealsense's synchronizing calls hand out the IMU
// at the video rate, too slow for OpenVINS's static initializer to see motion.
// Here each sensor has its own callback and runs at its own rate.
//
// macOS: the system's UVC driver owns the camera, so this program has to run as
// root. d455_vio runs it, and nothing else, with sudo.
//
// Infrared (--ir, --stereo) turns the D455's dot projector off unless --emitter
// is given: the projected pattern moves with the camera, so features tracked on
// it break the static-scene assumption of VIO.
//
// Frames are stamped at mid-exposure, as OVSS requires: librealsense's stamp is
// the start of readout, so it is moved back by the device's own metadata. With
// auto-exposure that shift changes from frame to frame, which the estimator's
// single camera-IMU time offset cannot absorb.
//
// --write-calib FILE writes a Kalibr camchain-imucam for exactly the cameras
// selected (and the --imu-frame chosen) from the device's own calibration, then
// exits without streaming. Use it as relative_config_imucam for OpenVINS.
//
// Build: see CMakeLists.txt (links against realsense2).
// Usage: d455_ovss_producer --help

#include <librealsense2/rs.hpp>

#include "device_calib.h"
#include "device_wait.h"
#include "kalibr_chain.h"
#include "timing.h"
#include "utils/sensor_stream.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef __APPLE__
#include <unistd.h>
#endif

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

int main(int argc, char **argv) {
  std::setvbuf(stderr, nullptr, _IOLBF, 0);
  if (const char *dbg = std::getenv("RS2_DEBUG"))
    if (*dbg == '1')
      rs2::log_to_console(RS2_LOG_SEVERITY_DEBUG);
  std::signal(SIGINT, on_sigint);
  std::signal(SIGTERM, on_sigint);

  int video_w = 848, video_h = 480, video_fps = 30;
  int gyro_fps = 200, accel_fps = 250;
  bool use_ir = false, stereo = false, keep_emitter = false;
  d455::ImuFrame imu_frame = d455::ImuFrame::Optical;
  std::string calib_path;   // --write-calib: write Kalibr chain and exit
  std::string preview_path; // if set, every Nth frame written as PGM for a live viewer
  size_t preview_every = 10;
  bool want_imu = true, want_video = true, raw_stamps = false;
  bool uncalibrated = false; // stream a camera whose distortion OVSS cannot describe
  int seconds = 0;  // 0: until Ctrl-C
  int wait_s = 30;  // for the camera to be plugged in; 0: until Ctrl-C
  double max_exposure_ms = 0; // 0: no cap, auto-exposure may use the whole frame time
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--ir")
      use_ir = true;
    else if (a == "--stereo")
      use_ir = stereo = true;
    else if (a == "--emitter")
      keep_emitter = true;
    else if (a == "--imu-frame" && i + 1 < argc) {
      if (!d455::parse_imu_frame(argv[++i], imu_frame)) {
        std::fprintf(stderr, "--imu-frame must be 'optical' or 'frd'\n");
        return 2;
      }
    } else if (a == "--write-calib" && i + 1 < argc)
      calib_path = argv[++i];
    else if (a == "--no-imu")
      want_imu = false;
    else if (a == "--imu-only")
      want_video = false;
    else if (a == "--seconds" && i + 1 < argc) {
      seconds = std::atoi(argv[++i]);
      if (seconds <= 0) {
        std::fprintf(stderr, "d455_ovss_producer: --seconds wants a positive number\n");
        return 2;
      }
    } else if (a == "--wait" && i + 1 < argc) {
      char *end = nullptr;
      const char *text = argv[++i];
      const long value = std::strtol(text, &end, 10);
      if (end == text || *end || value < 0 || value > 86400) {
        std::fprintf(stderr, "d455_ovss_producer: --wait wants seconds, 0 to 86400 (0: no limit)\n");
        return 2;
      }
      wait_s = static_cast<int>(value);
    } else if (a == "--max-exposure" && i + 1 < argc) {
      char *end = nullptr;
      max_exposure_ms = std::strtod(argv[++i], &end);
      if (*end || !(max_exposure_ms >= 0.1 && max_exposure_ms <= 33)) {
        std::fprintf(stderr, "d455_ovss_producer: --max-exposure wants milliseconds, 0.1 to 33\n");
        return 2;
      }
    } else if (a == "--raw-timestamps")
      raw_stamps = true;
    else if (a == "--uncalibrated")
      uncalibrated = true;
    else if (a == "--width" && i + 1 < argc)
      video_w = std::atoi(argv[++i]);
    else if (a == "--height" && i + 1 < argc)
      video_h = std::atoi(argv[++i]);
    else if (a == "--fps" && i + 1 < argc)
      video_fps = std::atoi(argv[++i]);
    else if (a == "--preview" && i + 1 < argc)
      preview_path = argv[++i];
    else if (a == "--preview-every" && i + 1 < argc)
      preview_every = static_cast<size_t>(std::max(1, std::atoi(argv[++i])));
    else if (a == "--help" || a == "-h") {
      std::fprintf(stderr,
                   "d455_ovss_producer [--ir | --stereo] [--emitter] [--no-imu] [--imu-frame optical|frd]\n"
                   "                   [--width W] [--height H] [--fps F]\n"
                   "                   [--preview PATH.pgm] [--preview-every N] [--write-calib FILE]\n"
                   "                   [--raw-timestamps] [--imu-only] [--seconds N] [--max-exposure MS]\n"
                   "                   [--wait N] [--uncalibrated]\n"
                   "\n"
                   "  --ir             IR-left (cam0) instead of color\n"
                   "  --stereo         IR-left (cam0) + IR-right (cam1), hardware-synchronized\n"
                   "  --emitter        keep the IR dot projector on (off by default for IR)\n"
                   "  --imu-frame F    optical: x right, y down, z forward (librealsense, default)\n"
                   "                   frd: x forward, y right, z down (upright camera reads -z,\n"
                   "                   the level reference of the OpenVINS fork's static init)\n"
                   "  --write-calib F  write a Kalibr camchain-imucam for the selected cameras and\n"
                   "                   IMU frame from the device's calibration, then exit\n"
                   "  --imu-only       no camera: a long still capture for ovss-imu-cal\n"
                   "  --seconds N      stop by itself after N seconds\n"
                   "  --wait N         give up when no camera is plugged in within N seconds\n"
                   "                   (default 30; 0 waits until Ctrl-C)\n"
                   "  --max-exposure MS  longest exposure auto-exposure may use (IR only); it raises\n"
                   "                   the gain instead. Less blur, but noisier, and dark in a dim room\n"
                   "  --raw-timestamps keep librealsense's start-of-readout frame stamps instead of\n"
                   "                   moving them to mid-exposure (for comparison)\n"
                   "  --uncalibrated   stream a camera whose distortion radtan cannot describe (the\n"
                   "                   D455's color camera); its record then carries no distortion\n");
      return 0;
    } else {
      std::fprintf(stderr, "d455_ovss_producer: unknown option or missing value: %s (see --help)\n", a.c_str());
      return 2;
    }
  }
  if (!want_imu && !want_video) {
    std::fprintf(stderr, "d455_ovss_producer: --no-imu and --imu-only leave nothing to stream\n");
    return 2;
  }
  if (!calib_path.empty() && !want_imu) {
    std::fprintf(stderr, "d455_ovss_producer: --write-calib needs the IMU (drop --no-imu)\n");
    return 2;
  }

  if (max_exposure_ms > 0 && !(use_ir && want_video)) {
    std::fprintf(stderr, "d455_ovss_producer: --max-exposure needs --ir or --stereo\n");
    return 2;
  }

  // --- 1. Grab the device (full info populated) -------------------------
  // Exit status 8: no camera. 130: Ctrl-C before the stream began, which is not
  // success, so that d455_vio does not go on without a calibration.
  rs2::context ctx;
  rs2::device dev;
  {
    std::string trouble; // why a camera that librealsense sees cannot be opened
    bool told = false;
    auto find = [&] {
      try {
        const auto list = ctx.query_devices();
        for (uint32_t i = 0; i < list.size(); ++i) {
          try {
            dev = list[i];
            return true;
          } catch (const rs2::error &e) {
            trouble = e.what();
          }
        }
      } catch (const rs2::error &e) {
        trouble = e.what();
      }
      if (!told)
        std::fprintf(stderr, "d455_ovss_producer: %s. Waiting %s, Ctrl-C to stop\n",
                     trouble.empty() ? "no RealSense camera yet; plug it in" : ("cannot open the camera: " + trouble).c_str(),
                     wait_s > 0 ? (std::to_string(wait_s) + " s").c_str() : "for it");
      told = true;
      return false;
    };
    auto stopped = [] { return g_stop.load(); };
    const d455::Wait result = d455::wait_until(find, stopped, std::chrono::seconds(wait_s));
    if (result == d455::Wait::TimedOut) {
      std::fprintf(stderr, "d455_ovss_producer: no RealSense camera after %d s. Check the cable and the USB 3 port, or "
                           "wait longer with --wait N\n", wait_s);
      if (!trouble.empty())
        std::fprintf(stderr, "d455_ovss_producer: the last attempt to open one failed: %s\n", trouble.c_str());
#ifdef __APPLE__
      if (geteuid() != 0)
        std::fprintf(stderr, "d455_ovss_producer: macOS gives the camera to root only; run it with sudo\n");
#endif
      return 8;
    }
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
    if (g_stop.load()) {
      std::fprintf(stderr, "d455_ovss_producer: stopped before the camera was ready\n");
      return 130;
    }
  }

  // --- 2. Find the sensors we need -------------------------------------
  rs2::sensor video_sensor, motion_sensor;
  rs2::stream_profile gyro_profile, accel_profile;
  const rs2_stream cam_stream = use_ir ? RS2_STREAM_INFRARED : RS2_STREAM_COLOR;
  // librealsense stream indices: color 0, IR-left 1, IR-right 2. Position in
  // this list is the OVSS / OpenVINS camera id.
  const std::vector<int> cam_indices = stereo ? std::vector<int>{1, 2} : std::vector<int>{use_ir ? 1 : 0};
  const char *const cam_names[] = {stereo || use_ir ? "d455_ir_left" : "d455_color", "d455_ir_right"};
  const rs2_format cam_fmt = use_ir ? RS2_FORMAT_Y8 : RS2_FORMAT_BGR8;
  const size_t n_cams = cam_indices.size();
  std::vector<rs2::video_stream_profile> video_profiles(n_cams);

  for (auto s : dev.query_sensors()) {
    // All cameras must come from one sensor (the IR pair shares the stereo
    // module); take the first sensor that offers every requested stream.
    std::vector<rs2::video_stream_profile> offered(n_cams);
    for (auto p : s.get_stream_profiles()) {
      for (size_t k = 0; k < n_cams; ++k) {
        if (p.stream_type() == cam_stream && p.stream_index() == cam_indices[k] && p.format() == cam_fmt &&
            p.fps() == video_fps) {
          auto vsp = p.as<rs2::video_stream_profile>();
          if (vsp && vsp.width() == video_w && vsp.height() == video_h)
            offered[k] = vsp;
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
    if (!video_sensor && std::all_of(offered.begin(), offered.end(), [](const rs2::stream_profile &p) { return bool(p); })) {
      video_sensor = s;
      video_profiles = offered;
    }
  }

  // The exact rate depends on the IMU in this unit (accelerometer 250 Hz on a
  // BMI055, 200 Hz on a BMI085): otherwise take the nearest one offered.
  if (want_imu && (!gyro_profile || !accel_profile)) {
    auto nearest = [&](rs2_stream type, int fps, rs2::stream_profile &best) {
      if (best)
        return;
      for (auto s : dev.query_sensors())
        for (auto p : s.get_stream_profiles())
          if (p.stream_type() == type && p.format() == RS2_FORMAT_MOTION_XYZ32F &&
              (!best || std::abs(p.fps() - fps) < std::abs(best.fps() - fps))) {
            best = p;
            motion_sensor = s;
          }
    };
    nearest(RS2_STREAM_GYRO, gyro_fps, gyro_profile);
    nearest(RS2_STREAM_ACCEL, accel_fps, accel_profile);
  }

  for (size_t k = 0; want_video && k < n_cams; ++k) {
    if (!video_profiles[k]) {
      std::fprintf(stderr, "d455_ovss_producer: no matching video profile (%s %dx%d@%d)\n", cam_names[k], video_w,
                   video_h, video_fps);
      if (dev.supports(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR) &&
          dev.get_info(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR)[0] == '2')
        std::fprintf(stderr, "d455_ovss_producer: the camera is on a USB 2 link; use a USB 3 port and cable\n");
      return 3;
    }
  }
  if (want_imu && (!gyro_profile || !accel_profile)) {
    std::fprintf(stderr, "d455_ovss_producer: motion profiles missing (gyro=%d accel=%d)\n", (int)!!gyro_profile,
                 (int)!!accel_profile);
#ifdef __APPLE__
    std::fprintf(stderr, "d455_ovss_producer: this librealsense gives no access to the IMU; run as root, and update "
                         "it (brew upgrade librealsense)\n");
#endif
    return 4;
  }
  if (!want_imu) {
    std::fprintf(stderr, "d455_ovss_producer: --no-imu, skipping motion sensor\n");
  }

  // --- 2b. Optionally write the device calibration and stop --------------
  if (!calib_path.empty()) {
    auto info = [&](rs2_camera_info i) {
      try {
        return dev.supports(i) ? std::string(dev.get_info(i)) : std::string("?");
      } catch (const rs2::error &) {
        return std::string("?");
      }
    };
    std::string yaml;
    try {
      std::vector<std::string> comment = {
          "Generated by d455_ovss_producer from the device's own calibration.",
          info(RS2_CAMERA_INFO_NAME) + ", serial " + info(RS2_CAMERA_INFO_SERIAL_NUMBER) + ", firmware " +
              info(RS2_CAMERA_INFO_FIRMWARE_VERSION),
          std::string("Cameras: ") + (stereo ? "IR-left, IR-right" : cam_names[0]) + " " + std::to_string(video_w) +
              "x" + std::to_string(video_h) + " @ " + std::to_string(video_fps) + " fps",
          std::string("IMU axes: ") + d455::imu_frame_name(imu_frame) +
              " -- stream with the same --imu-frame or this file is wrong.",
          "The IMU pose is librealsense's (CAD values unless the IMU was custom-calibrated); refine with Kalibr."};
      yaml = d455::kalibr_imucam_yaml(d455::collect_calibration(video_profiles, gyro_profile, imu_frame), comment);
    } catch (const std::exception &e) {
      std::fprintf(stderr, "d455_ovss_producer: cannot export calibration: %s\n", e.what());
      return 7;
    }
    if (calib_path == "-") {
      std::fputs(yaml.c_str(), stdout);
      return std::fflush(stdout) == 0 ? 0 : 7;
    }
    const std::string tmp = calib_path + ".tmp";
    {
      std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
      out << yaml;
      if (!out.flush()) {
        std::fprintf(stderr, "d455_ovss_producer: cannot write %s\n", tmp.c_str());
        return 7;
      }
    }
    if (std::rename(tmp.c_str(), calib_path.c_str()) != 0) {
      std::fprintf(stderr, "d455_ovss_producer: cannot replace %s\n", calib_path.c_str());
      return 7;
    }
    std::fprintf(stderr, "d455_ovss_producer: wrote %zu-camera Kalibr chain (IMU frame %s) to %s\n", n_cams,
                 d455::imu_frame_name(imu_frame), calib_path.c_str());
    return 0;
  }

  // --- 3. Emit header + camera record BEFORE opening sensors ------------
  // OVSS holds the same two models as Kalibr, radtan and equidistant, so the
  // record refuses what the calibration export refuses.
  std::vector<StreamCamera> cameras;
  for (size_t k = 0; want_video && k < n_cams; ++k) {
    auto intr = video_profiles[k].get_intrinsics();
    StreamCamera c;
    c.cam = static_cast<uint32_t>(k);
    c.width = intr.width;
    c.height = intr.height;
    c.fx = intr.fx;
    c.fy = intr.fy;
    c.cx = intr.ppx;
    c.cy = intr.ppy;
    try {
      const d455::CameraCalib calib = d455::camera_calib(video_profiles[k]);
      c.distortion.assign(calib.dist, calib.dist + 4);
      c.model = calib.equidistant ? StreamModel::Equidistant : StreamModel::Radtan;
    } catch (const std::runtime_error &e) {
      if (!uncalibrated) {
        std::fprintf(stderr, "d455_ovss_producer: %s\n", e.what());
        std::fprintf(stderr, "d455_ovss_producer: or stream it with --uncalibrated, which leaves the distortion out\n");
        return 7;
      }
      std::fprintf(stderr, "d455_ovss_producer: warning: %s\n", e.what());
      std::fprintf(stderr, "d455_ovss_producer: warning: %s is streamed without distortion terms; use a calibration of "
                           "your own\n", cam_names[k]);
    }
    c.readout_s = 0.0;
    c.name = cam_names[k];
    cameras.push_back(c);
  }
  SensorStreamWriter writer(stdout);
  std::mutex out_mu;
  for (const StreamCamera &c : cameras) {
    writer.camera(c);
    std::fflush(stdout);
    std::fprintf(stderr, "d455_ovss_producer: emitted camera %u %s (%dx%d fx=%.1f fy=%.1f model=%s)\n", c.cam,
                 c.name.c_str(), c.width, c.height, c.fx, c.fy,
                 c.distortion.empty() ? "unknown" : c.model == StreamModel::Equidistant ? "equidistant" : "radtan");
  }

  // --- 4. Open sensors with their own callbacks -------------------------
  d455::ImuMerger merger; // guarded by out_mu
  std::atomic<float> last_exposure_ms{0};
  std::atomic<int> last_gain{-1}; // -1: the camera does not report it
  double exposure_shift = 0; // s, last known; guarded by out_mu
  bool shift_known = false, shift_warned = false;
  std::atomic<size_t> n_frames{0}, n_imu{0}, n_accel{0};
  std::atomic<size_t> n_cam_frames[2]{{0}, {0}};
  std::atomic<int> video_clock{-1}, imu_clock{-1};
  // Camera and IMU stamps are only comparable on one clock, and host arrival
  // times carry USB jitter. Say so once, instead of letting VIO drift on it.
  auto note_clock = [&](const rs2::frame &f, std::atomic<int> &mine, const std::atomic<int> &other, const char *what) {
    const int clock = f.get_frame_timestamp_domain();
    if (mine.exchange(clock) == clock)
      return;
    std::fprintf(stderr, "d455_ovss_producer: %s clock: %s\n", what,
                 rs2_timestamp_domain_to_string(static_cast<rs2_timestamp_domain>(clock)));
    if (clock == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME)
      std::fprintf(stderr, "d455_ovss_producer: warning: %s stamps are host arrival times, not the camera's\n", what);
    if (other.load() >= 0 && other.load() != clock)
      std::fprintf(stderr, "d455_ovss_producer: warning: camera and IMU are on different clocks\n");
  };
  const d455::Pose imu_rot = d455::imu_out_from_device(imu_frame);

  // Called by the merger, with out_mu held, for each completed IMU sample.
  auto emit_imu = [&](double t, const d455::Vec3 &w, const d455::Vec3 &a) {
    StreamImu s;
    s.t = t;
    d455::rotate(imu_rot, w.data(), s.w);
    d455::rotate(imu_rot, a.data(), s.a);
    s.temperature_c = std::numeric_limits<double>::quiet_NaN();
    writer.imu(s);
    n_imu.fetch_add(1);
  };

  auto on_motion = [&](const rs2::frame &f) {
    if (g_stop.load())
      return;
    auto mf = f.as<rs2::motion_frame>();
    if (!mf)
      return;
    note_clock(f, imu_clock, video_clock, "IMU");
    const double t = sec_from_hw_ms(mf.get_timestamp());
    const rs2_vector m = mf.get_motion_data();
    const d455::Vec3 v = {m.x, m.y, m.z};
    std::lock_guard<std::mutex> lk(out_mu);
    try {
      if (mf.get_profile().stream_type() == RS2_STREAM_ACCEL) {
        n_accel.fetch_add(1);
        merger.accel(t, v, emit_imu);
      } else if (mf.get_profile().stream_type() == RS2_STREAM_GYRO) {
        merger.gyro(t, v, emit_imu);
      }
    } catch (const std::exception &e) {
      std::fprintf(stderr, "d455_ovss_producer: writer error (imu): %s\n", e.what());
      g_stop.store(true);
    }
  };

  auto on_view = [&](const rs2::video_frame &vf) {
    const int idx = vf.get_profile().stream_index();
    size_t cam = n_cams;
    for (size_t k = 0; k < n_cams; ++k)
      if (cam_indices[k] == idx && vf.get_profile().stream_type() == cam_stream)
        cam = k;
    if (cam == n_cams)
      return;
    note_clock(vf, video_clock, imu_clock, "camera");
    const int w = vf.get_width();
    const int h = vf.get_height();
    const int stride = vf.get_stride_in_bytes();
    const double t = sec_from_hw_ms(vf.get_timestamp());
    StreamFrame frame;
    frame.cam = static_cast<uint32_t>(cam);
    frame.t = t;
    frame.exposure_s = 0.f;
    // The IR pair shares one exposure and SDK timestamp; an explicit key lets
    // ov_msckf_replay bundle the views without relying on its 0.5 ms window.
    frame.sync_ns = n_cams > 1 ? static_cast<int64_t>(std::llround(t * 1e9)) : -1;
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
    if (cam == 0) {
      last_exposure_ms.store(frame.exposure_s * 1e3f);
      if (vf.supports_frame_metadata(RS2_FRAME_METADATA_GAIN_LEVEL))
        last_gain.store(static_cast<int>(vf.get_frame_metadata(RS2_FRAME_METADATA_GAIN_LEVEL)));
    }
    double shift = 0;
    const bool have_shift =
        !raw_stamps && vf.supports_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP) &&
        vf.supports_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP) &&
        d455::mid_exposure_offset(vf.get_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP),
                                  vf.get_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP), shift);
    std::lock_guard<std::mutex> lk(out_mu);
    if (have_shift) {
      if (!shift_known)
        std::fprintf(stderr, "d455_ovss_producer: frames stamped at mid-exposure (first shift %.3f ms)\n", shift * 1e3);
      exposure_shift = shift;
      shift_known = true;
    } else if (!raw_stamps && !shift_warned) {
      // Reuse the last shift rather than let one frame jump by it.
      std::fprintf(stderr, "d455_ovss_producer: warning: frame without exposure timestamps; %s\n",
                   shift_known ? "using the previous shift" : "stamping at start of readout");
      shift_warned = true;
    }
    frame.t += exposure_shift;
    try {
      writer.frame(frame);
      n_frames.fetch_add(1);
      // fetch_add returns the value *before* the add, so frame 0 hits
      // frame_idx==0 → preview on the first frame, every N thereafter,
      // with no TOCTOU between the read and the increment.
      const size_t frame_idx = n_cam_frames[cam].fetch_add(1);
      if (cam == 0 && !preview_path.empty() && (frame_idx % preview_every == 0)) {
        std::string tmp = preview_path + ".tmp";
        if (FILE *fp = std::fopen(tmp.c_str(), "wb")) {
          std::fprintf(fp, "P5\n%d %d\n255\n", w, h);
          std::fwrite(frame.pixels.data(), 1, frame.pixels.size(), fp);
          std::fclose(fp);
          std::rename(tmp.c_str(), preview_path.c_str());
        }
      }
    } catch (const std::exception &e) {
      std::fprintf(stderr, "d455_ovss_producer: writer error (frame): %s\n", e.what());
      g_stop.store(true);
    }
  };

  auto on_video = [&](const rs2::frame &f) {
    if (g_stop.load())
      return;
    if (auto fs = f.as<rs2::frameset>()) {
      for (auto part : fs)
        if (auto vf = part.as<rs2::video_frame>())
          on_view(vf);
    } else if (auto vf = f.as<rs2::video_frame>()) {
      on_view(vf);
    }
  };

  for (auto s : dev.query_sensors()) {
    try {
      // One clock for the camera and the IMU, and the IMU's factory scale and
      // bias. Both are librealsense's defaults; a viewer may have changed them.
      if (s.supports(RS2_OPTION_GLOBAL_TIME_ENABLED))
        s.set_option(RS2_OPTION_GLOBAL_TIME_ENABLED, 1.f);
      if (s.supports(RS2_OPTION_ENABLE_MOTION_CORRECTION))
        s.set_option(RS2_OPTION_ENABLE_MOTION_CORRECTION, 1.f);
    } catch (const rs2::error &e) {
      std::fprintf(stderr, "d455_ovss_producer: warning: cannot set clock or IMU correction: %s\n", e.what());
    }
  }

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

  if (want_video && use_ir) {
    try {
      if (video_sensor.supports(RS2_OPTION_EMITTER_ENABLED)) {
        video_sensor.set_option(RS2_OPTION_EMITTER_ENABLED, keep_emitter ? 1.f : 0.f);
        std::fprintf(stderr, "d455_ovss_producer: IR emitter %s\n", keep_emitter ? "on (--emitter)" : "off");
      }
    } catch (const rs2::error &e) {
      std::fprintf(stderr, "d455_ovss_producer: warning: cannot set IR emitter: %s\n", e.what());
    }
  }

  // Auto-exposure on, and its limit set for this run. Both live in the camera
  // until it is unplugged, so an earlier run or a viewer may have changed them.
  // The limit is only accepted before the sensor is opened.
  if (want_video && use_ir) {
    try {
      if (video_sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
        video_sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1.f);
      if (max_exposure_ms > 0) {
        video_sensor.set_option(RS2_OPTION_AUTO_EXPOSURE_LIMIT, static_cast<float>(std::round(max_exposure_ms * 1000)));
        std::fprintf(stderr, "d455_ovss_producer: exposure capped at %.1f ms\n",
                     video_sensor.get_option(RS2_OPTION_AUTO_EXPOSURE_LIMIT) * 1e-3);
      } else if (video_sensor.supports(RS2_OPTION_AUTO_EXPOSURE_LIMIT_TOGGLE)) {
        video_sensor.set_option(RS2_OPTION_AUTO_EXPOSURE_LIMIT_TOGGLE, 0.f);
      }
    } catch (const rs2::error &e) {
      std::fprintf(stderr, "d455_ovss_producer: %s: %s\n",
                   max_exposure_ms > 0 ? "cannot cap the exposure" : "warning: cannot reset auto-exposure", e.what());
      if (max_exposure_ms > 0) {
        if (want_imu) {
          motion_sensor.stop();
          motion_sensor.close();
        }
        return 6;
      }
    }
  }

  if (want_video) try {
    video_sensor.open(std::vector<rs2::stream_profile>(video_profiles.begin(), video_profiles.end()));
    video_sensor.start(on_video);
    std::fprintf(stderr, "d455_ovss_producer: video sensor started (%s %dx%d@%d, IMU frame %s)\n",
                 stereo ? "IR-left + IR-right" : cam_names[0], video_w, video_h, video_fps,
                 d455::imu_frame_name(imu_frame));
  } catch (const rs2::error &e) {
    std::fprintf(stderr, "d455_ovss_producer: video start failed: %s\n", e.what());
    if (want_imu) {
      motion_sensor.stop();
      motion_sensor.close();
    }
    return 6;
  }

  std::fprintf(stderr, "d455_ovss_producer: streaming. Ctrl-C to stop.\n");

  const auto started = std::chrono::steady_clock::now();
  auto last_stat = started;
  while (!g_stop.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    auto now = std::chrono::steady_clock::now();
    if (seconds > 0 && now - started >= std::chrono::seconds(seconds))
      break;
    if (std::chrono::duration_cast<std::chrono::seconds>(now - last_stat).count() >= 5) {
      // One line, so that it does not bury what d455_vio says beside it.
      char split[64] = "", light[64] = "";
      if (n_cams > 1)
        std::snprintf(split, sizeof split, " (left %zu, right %zu)", n_cam_frames[0].load(), n_cam_frames[1].load());
      if (want_video && last_exposure_ms.load() > 0) {
        const int n = std::snprintf(light, sizeof light, " exposure=%.1f ms", last_exposure_ms.load());
        if (last_gain.load() >= 0)
          std::snprintf(light + n, sizeof light - n, " gain=%d", last_gain.load());
      }
      std::fprintf(stderr, "d455_ovss_producer: frames=%zu%s imu=%zu accel=%zu%s\n", n_frames.load(), split, n_imu.load(),
                   n_accel.load(), light);
      last_stat = now;
    }
  }

  if (want_video) try {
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
  std::fprintf(stderr, "d455_ovss_producer: clean shutdown (frames=%zu imu=%zu accel=%zu motion dropped=%zu)\n",
               n_frames.load(), n_imu.load(), n_accel.load(), merger.dropped());
  return 0;
}
