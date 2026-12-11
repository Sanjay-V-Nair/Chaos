#include "solve/filter.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace chaos {
namespace {

struct Biquad {
  double b0, b1, b2, a1, a2;
};

Biquad low_pass(double rate_hz, double cutoff_hz) {
  const double k = std::tan(std::numbers::pi * cutoff_hz / rate_hz);  // bilinear transform, pre-warped
  const double norm = 1 / (1 + std::numbers::sqrt2 * k + k * k);
  const double b0 = k * k * norm;
  return {b0, 2 * b0, b0, 2 * (k * k - 1) * norm, (1 - std::numbers::sqrt2 * k + k * k) * norm};
}

// One pass, direct form II transposed, state started as if the signal had always been x[0].
void run(const Biquad& f, std::vector<double>& x) {
  double z2 = (f.b2 - f.a2) * x[0];
  double z1 = (f.b1 - f.a1) * x[0] + z2;
  for (double& v : x) {
    const double in = v;
    const double out = f.b0 * in + z1;
    z1 = f.b1 * in - f.a1 * out + z2;
    z2 = f.b2 * in - f.a2 * out;
    v = out;
  }
}


}  // namespace

std::vector<double> butterworth_zero_lag(std::span<const double> x, double rate_hz, double cutoff_hz) {
  // Clamped below Nyquist: at 24 fps the 9 Hz end-joint cutoff would otherwise design past it.
  const double design = std::min(cutoff_hz / 0.802, 0.4 * rate_hz);
  if (x.size() < 3) return {x.begin(), x.end()};
  const size_t n = x.size(), pad = std::min<size_t>(n - 1, 6);
  std::vector<double> ext;
  ext.reserve(n + 2 * pad);
  for (size_t i = pad; i >= 1; --i) ext.push_back(2 * x[0] - x[i]);
  ext.insert(ext.end(), x.begin(), x.end());
  for (size_t i = 1; i <= pad; ++i) ext.push_back(2 * x[n - 1] - x[n - 1 - i]);

  const Biquad f = low_pass(rate_hz, design);
  run(f, ext);
  std::reverse(ext.begin(), ext.end());
  run(f, ext);
  std::reverse(ext.begin(), ext.end());
  return {ext.begin() + static_cast<std::ptrdiff_t>(pad), ext.begin() + static_cast<std::ptrdiff_t>(pad + n)};
}

}  // namespace chaos
