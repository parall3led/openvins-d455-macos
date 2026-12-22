// timing.h: mid-exposure stamps and gyro/accel merging, no camera needed.
#include "timing.h"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <vector>

#define CHECK(x)                                                                                                       \
  do {                                                                                                                 \
    if (!(x)) {                                                                                                        \
      std::cerr << "failed line " << __LINE__ << ": " << #x << "\n";                                                   \
      return EXIT_FAILURE;                                                                                             \
    }                                                                                                                  \
  } while (false)

int main() {
  using d455::ImuMerger;
  using d455::Vec3;

  // An 8 ms exposure: mid-exposure is 4 ms before readout starts.
  double off = 1;
  CHECK(d455::mid_exposure_offset(1000000, 1004000, off) && std::fabs(off + 0.004) < 1e-12);
  // The device counter wrapped between the two, as uint32 and as a negative.
  CHECK(d455::mid_exposure_offset(int64_t(UINT32_MAX) - 1, 2, off) && std::fabs(off + 4e-6) < 1e-12);
  CHECK(d455::mid_exposure_offset(-2, 2, off) && std::fabs(off + 4e-6) < 1e-12);
  // Nonsense leaves the offset alone.
  off = 7;
  CHECK(!d455::mid_exposure_offset(0, 300000, off) && off == 7);

  struct Out {
    double t;
    Vec3 w, a;
  };
  std::vector<Out> out;
  auto emit = [&](double t, const Vec3 &w, const Vec3 &a) { out.push_back({t, w, a}); };
  {
    ImuMerger m;
    m.gyro(0.000, {7, 0, 0}, emit);
    m.accel(0.001, {1, 0, 0}, emit);
    m.gyro(0.003, {7, 0, 0}, emit);
    CHECK(out.empty()); // waits for the accel sample after it
    m.accel(0.005, {5, 0, 0}, emit);
    CHECK(out.size() == 1 && m.dropped() == 1); // 0.000 precedes all accel data
    CHECK(out[0].t == 0.003 && out[0].w[0] == 7 && std::fabs(out[0].a[0] - 3) < 1e-9);
    m.accel(0.009, {9, 0, 0}, emit);
    m.gyro(0.004, {7, 0, 0}, emit); // delivered late, still between 0.001 and 0.005
    CHECK(out.size() == 2 && std::fabs(out[1].a[0] - 4) < 1e-9);
    m.gyro(0.004, {7, 0, 0}, emit); // repeated and backwards samples are dropped
    m.accel(0.008, {9, 0, 0}, emit);
    CHECK(out.size() == 2 && m.dropped() == 3);
    m.gyro(0.020, {7, 0, 0}, emit);
    m.accel(0.100, {100, 0, 0}, emit); // 91 ms accel gap: not bridged
    CHECK(out.size() == 2 && m.dropped() == 4 && m.pending() == 0);
  }
  {
    // D455 rates, samples arriving in time order, a 3 Hz 10 m/s^2 shake:
    // interpolation follows it; holding the last accel reading would not.
    out.clear();
    ImuMerger m;
    auto truth = [](double t) { return 10 * std::sin(2 * 3.14159265358979 * 3 * t); };
    double held = 0, worst_held = 0, worst = 0;
    int ia = 0, ig = 0;
    while (ig < 400) {
      const double ta = ia / 250.0, tg = ig / 200.0 + 0.0013;
      if (ta <= tg) {
        held = truth(ta);
        m.accel(ta, {held, 0, 0}, emit);
        ++ia;
      } else {
        worst_held = std::max(worst_held, std::fabs(held - truth(tg)));
        m.gyro(tg, {0, 0, 0}, emit);
        ++ig;
      }
    }
    for (const auto &o : out)
      worst = std::max(worst, std::fabs(o.a[0] - truth(o.t)));
    CHECK(out.size() >= 399 && m.dropped() == 0);
    std::cout << "worst accel error in a 3 Hz shake: held " << worst_held << ", interpolated " << worst << " m/s^2\n";
    CHECK(worst < 0.01 && worst_held > 0.3);
  }
  std::cout << "timing tests passed\n";
  return EXIT_SUCCESS;
}
