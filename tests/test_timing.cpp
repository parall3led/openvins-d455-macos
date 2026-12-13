#include "../d455_ovss_producer/timing.h"
#include <cassert>

int main() {
  using namespace d455;
  assert(std::abs(center(1, UINT32_MAX - 1, 2) - .999996) < 1e-12);
  assert(center(1, -2, 2) == center(1, UINT32_MAX - 1, 2));
  assert(std::abs(center(1, 2, UINT32_MAX - 1) - 1.000004) < 1e-12);
  try {
    center(1, 300000, 0);
    assert(false);
  } catch (const std::runtime_error &) {}

  Motion m;
  int count = 0;
  auto emit = [&](Sample g, Vec a) {
    assert(g.v[0] == 7 && std::abs(a[0] - g.t * 1000) < 1e-8);
    ++count;
  };
  m.push(false, {0, {7}}, emit);
  m.push(true, {.001, {1}}, emit);
  m.push(false, {.003, {7}}, emit);
  assert(count == 0);
  m.push(true, {.005, {5}}, emit);
  assert(count == 1 && m.dropped == 1);
  m.push(true, {.009, {9}}, emit);
  m.push(false, {.004, {7}}, emit);
  assert(count == 2);
  m.push(false, {.020, {7}}, emit);
  m.push(true, {.100, {100}}, emit);
  assert(count == 2 && m.dropped == 2 && !m.pending());
  try {
    m.push(true, {.099, {99}}, emit);
    assert(false);
  } catch (const std::runtime_error &) {}

  struct Frame { int cam; double t; int64_t sync_ns = -1; };
  Stereo<Frame> stereo;
  Frame first{0, 1}, second{1, 2}, third{0, 2};
  assert(!stereo.pair(first));
  assert(!stereo.pair(second));
  auto right = stereo.pair(third);
  assert(right && right->cam == 1 && third.cam == 0 && stereo.unmatched() == 1);
  assert(right->sync_ns == 2000000000 && right->sync_ns == third.sync_ns);
  assert(!stereo.pair(first));
  assert(!stereo.pair(first));
  second = {1, 1};
  right = stereo.pair(second);
  assert(right && right->cam == 1 && second.cam == 0);
}
