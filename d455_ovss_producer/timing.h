// Sample timing for the D455 producer. No librealsense types, so it is unit
// tested without a camera (tests/test_timing.cpp).
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>

namespace d455 {

// Seconds to add to the SDK timestamp to reach mid-exposure. librealsense
// stamps a D400 frame when readout starts (FRAME_TIMESTAMP) and gives the
// middle of the exposure as SENSOR_TIMESTAMP; OVSS wants the latter. Both are
// 32-bit microsecond counters, so the difference is taken modulo 2^32, which
// also handles librealsense returning a negative value after a wrap. Returns
// false when the pair makes no sense (more than 200 ms apart).
inline bool mid_exposure_offset(int64_t sensor_us, int64_t frame_us, double &offset_s) {
  const auto delta = static_cast<int32_t>(static_cast<uint32_t>(sensor_us) - static_cast<uint32_t>(frame_us));
  if (delta > 200000 || delta < -200000)
    return false;
  offset_s = delta * 1e-6;
  return true;
}

using Vec3 = std::array<double, 3>;

// Pairs every gyro sample with the accelerometer interpolated at its time. A
// gyro sample waits (about one accel period) for the accel sample after it:
// using only what has already arrived would hold the last reading, up to one
// period stale. Not thread safe; call under the producer's output lock.
class ImuMerger {
public:
  static constexpr double kMaxGap = 0.05; // s; no interpolation across a longer accel gap
  static constexpr size_t kMaxQueue = 64;

  // emit(t, gyro, accel) runs for each gyro sample that can be completed.
  template <class Emit> void accel(double t, const Vec3 &v, Emit emit) {
    if (!accept(t, last_accel_))
      return;
    accel_.push_back({t, v});
    if (accel_.size() > kMaxQueue)
      accel_.pop_front();
    drain(emit);
  }
  template <class Emit> void gyro(double t, const Vec3 &v, Emit emit) {
    if (!accept(t, last_gyro_))
      return;
    gyro_.push_back({t, v});
    if (gyro_.size() > kMaxQueue) {
      gyro_.pop_front();
      ++dropped_;
    }
    drain(emit);
  }
  size_t dropped() const { return dropped_; }
  size_t pending() const { return gyro_.size(); }

private:
  struct Sample {
    double t;
    Vec3 v;
  };
  // Samples that repeat or go back in time are dropped, not fatal.
  bool accept(double t, double &last) {
    if (!std::isfinite(t) || t <= last) {
      ++dropped_;
      return false;
    }
    last = t;
    return true;
  }
  template <class Emit> void drain(Emit &emit) {
    while (!gyro_.empty() && accel_.size() >= 2 && gyro_.front().t <= accel_.back().t) {
      const Sample g = gyro_.front();
      gyro_.pop_front();
      while (accel_.size() > 2 && accel_[1].t < g.t)
        accel_.pop_front();
      const Sample &a = accel_[0], &b = accel_[1];
      if (g.t < a.t || b.t - a.t > kMaxGap) {
        ++dropped_;
        continue;
      }
      const double u = (g.t - a.t) / (b.t - a.t);
      Vec3 v;
      for (size_t i = 0; i < 3; ++i)
        v[i] = a.v[i] + u * (b.v[i] - a.v[i]);
      emit(g.t, g.v, v);
    }
  }
  std::deque<Sample> accel_, gyro_;
  double last_accel_ = -std::numeric_limits<double>::infinity();
  double last_gyro_ = -std::numeric_limits<double>::infinity();
  size_t dropped_ = 0;
};

} // namespace d455
