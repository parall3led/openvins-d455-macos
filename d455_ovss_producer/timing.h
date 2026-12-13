#pragma once
#include <array>
#include <optional>
#include <utility>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace d455 {
// D400 UVC counters are microseconds. Keep the SDK clock epoch.
inline double center(double sdk, int64_t sensor, int64_t hardware) {
  if (sensor < INT32_MIN || sensor > UINT32_MAX || hardware < 0 || hardware > UINT32_MAX)
    throw std::runtime_error("invalid D400 timestamp metadata");
  int64_t delta = uint32_t(sensor - hardware);
  if (delta > INT32_MAX) delta -= (int64_t{1} << 32);
  if (std::abs(delta) > 200000)
    throw std::runtime_error("exposure correction exceeds 200 ms");
  return sdk + delta * 1e-6;
}

// Both IR images come from one D455 exposure. Never pair nearest neighbours.
template<class Frame>
class Stereo {
  std::optional<Frame> pending;
  size_t discarded = 0;
public:
  size_t unmatched() const { return discarded + pending.has_value(); }
  std::optional<Frame> pair(Frame &frame) {
    if (!pending || pending->t != frame.t || pending->cam == frame.cam) {
      if (pending) ++discarded;
      pending = std::move(frame);
      return std::nullopt;
    }
    if (frame.cam) std::swap(frame, *pending);
    pending->sync_ns = frame.sync_ns = std::llround(frame.t * 1e9);
    return std::exchange(pending, std::nullopt);
  }
};

using Vec = std::array<double, 3>;
struct Sample { double t; Vec v; };

// Called under the output lock. Retain history for delayed gyro callbacks.
class Motion {
  std::deque<Sample> accelerations, gyros;
  double last_gyro = -INFINITY;
public:
  size_t dropped = 0;
  template<class Emit>
  void push(bool accel, Sample sample, Emit emit) {
    if (!std::isfinite(sample.t) ||
        (accel ? (!accelerations.empty() && sample.t <= accelerations.back().t)
               : sample.t <= last_gyro))
      throw std::runtime_error("invalid or nonmonotonic motion timestamp");
    if (!accel) last_gyro = sample.t;
    auto &queue = accel ? accelerations : gyros;
    queue.push_back(sample);
    if (queue.size() > 64) {
      queue.pop_front();
      if (!accel) ++dropped;
    }
    while (!gyros.empty() && accelerations.size() >= 2) {
      auto g = gyros.front();
      if (g.t > accelerations.back().t) break;
      gyros.pop_front();
      while (accelerations.size() > 2 && accelerations[1].t < g.t)
        accelerations.pop_front();
      auto &a = accelerations[0], &b = accelerations[1];
      if (g.t < a.t || b.t - a.t > 0.05) {
        ++dropped;
        continue;
      }
      double u = (g.t - a.t) / (b.t - a.t);
      Vec v;
      for (int i = 0; i < 3; ++i) v[i] = a.v[i] + u * (b.v[i] - a.v[i]);
      emit(g, v);
    }
  }
  size_t pending() const { return gyros.size(); }
};
} // namespace d455
