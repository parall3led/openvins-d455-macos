// device_wait.h: found, Ctrl-C and giving up. No camera and no librealsense.
#include "device_wait.h"

#include <cstdlib>
#include <iostream>

using namespace std::chrono;
using d455::Wait;
using d455::wait_until;

#define CHECK(x)                                                                                                       \
  do {                                                                                                                 \
    if (!(x)) {                                                                                                        \
      std::cerr << "failed line " << __LINE__ << ": " << #x << "\n";                                                   \
      return EXIT_FAILURE;                                                                                             \
    }                                                                                                                  \
  } while (false)

int main() {
  const auto never = [] { return false; };
  const auto now = [] { return steady_clock::now(); };
  int tries = 0;

  // Already there: no waiting, and a limit is no obstacle.
  CHECK(wait_until([&] { return ++tries == 1; }, never, milliseconds(1)) == Wait::Found && tries == 1);

  // Plugged in later.
  tries = 0;
  CHECK(wait_until([&] { return ++tries == 4; }, never, seconds(60), milliseconds(5)) == Wait::Found && tries == 4);

  // Never plugged in: gives up, but not early.
  auto start = now();
  CHECK(wait_until(never, never, milliseconds(120), milliseconds(10)) == Wait::TimedOut);
  CHECK(now() - start >= milliseconds(120));

  // Ctrl-C without a limit, in the middle of a period far longer than the test may take.
  start = now();
  CHECK(wait_until(never, [&] { return now() - start > milliseconds(120); }, milliseconds(0), hours(1)) == Wait::Stopped);

  // Ctrl-C before the first look: the camera is not touched any more.
  tries = 0;
  CHECK(wait_until([&] { return ++tries > 0; }, [] { return true; }, milliseconds(0)) == Wait::Stopped && tries == 0);

  std::cout << "device wait tests passed\n";
  return EXIT_SUCCESS;
}
