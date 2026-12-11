#include "solve/filter.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

using namespace chaos;
using Catch::Approx;

namespace {

std::vector<double> sine(double hz, int n, double rate = 30) {
  std::vector<double> x(n);
  for (int i = 0; i < n; ++i) x[i] = std::sin(2 * std::numbers::pi * hz * i / rate);
  return x;
}

double peak(const std::vector<double>& x, int from, int to) {
  double m = 0;
  for (int i = from; i < to; ++i) m = std::max(m, std::fabs(x[i]));
  return m;
}

}  // namespace

TEST_CASE("a constant signal passes unchanged") {
  const std::vector<double> x(50, 3.25);
  for (double v : butterworth_zero_lag(x, 30, 6)) CHECK(v == Approx(3.25).margin(1e-9));
}

TEST_CASE("a 1 Hz sine at 30 Hz keeps amplitude and phase") {
  const auto x = sine(1, 300);
  const auto y = butterworth_zero_lag(x, 30, 6);
  CHECK(peak(y, 60, 240) == Approx(1).margin(0.01));
  // Zero lag: the maximum inside one period sits at the same sample.
  const auto in_max = std::max_element(x.begin() + 150, x.begin() + 180) - x.begin();
  const auto out_max = std::max_element(y.begin() + 150, y.begin() + 180) - y.begin();
  CHECK(in_max == out_max);
}

TEST_CASE("a 12 Hz sine is attenuated below 10 %") {
  const auto y = butterworth_zero_lag(sine(12, 300), 30, 6);
  CHECK(peak(y, 60, 240) < 0.1);
}

TEST_CASE("filtering 1, 2 and 5 samples returns them unchanged in length") {
  for (int n : {1, 2, 5}) {
    const auto x = sine(2, n);
    const auto y = butterworth_zero_lag(x, 30, 6);
    REQUIRE(y.size() == x.size());
    for (double v : y) CHECK(std::isfinite(v));
  }
}

TEST_CASE("output is bit-identical across runs") {
  const auto x = sine(3.3, 97);
  CHECK(butterworth_zero_lag(x, 30, 6) == butterworth_zero_lag(x, 30, 6));
}
