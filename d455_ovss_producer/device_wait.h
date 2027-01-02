// device_wait.h -- wait for something without losing Ctrl-C.
//
// librealsense's own wait, device_hub::wait_for_device(), does not return until
// a camera is plugged in, and nothing can interrupt it. This polls instead. Free
// of librealsense, so it can be tested anywhere.

#ifndef D455_DEVICE_WAIT_H
#define D455_DEVICE_WAIT_H

#include <algorithm>
#include <chrono>
#include <thread>

namespace d455 {

enum class Wait { Found, Stopped, TimedOut };

/// Calls find() every `period` until it returns true, stopped() does, or `limit`
/// is over (0: no limit). Always tries at least once.
template <class Find, class Stopped>
Wait wait_until(Find find, Stopped stopped, std::chrono::milliseconds limit,
                std::chrono::milliseconds period = std::chrono::milliseconds(500)) {
  const auto start = std::chrono::steady_clock::now();
  for (;;) {
    if (stopped())
      return Wait::Stopped;
    if (find())
      return Wait::Found;
    // Short naps, so that Ctrl-C is not kept waiting for a whole period.
    for (auto napped = std::chrono::milliseconds(0); napped < period; napped += std::chrono::milliseconds(50)) {
      if (stopped())
        return Wait::Stopped;
      if (limit.count() > 0 && std::chrono::steady_clock::now() - start >= limit)
        return Wait::TimedOut;
      std::this_thread::sleep_for(std::min(period - napped, std::chrono::milliseconds(50)));
    }
  }
}

} // namespace d455

#endif // D455_DEVICE_WAIT_H
