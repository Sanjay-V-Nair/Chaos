#include "media/shot_cuts.h"

#include <catch2/catch_test_macros.hpp>

#include <vector>

namespace {
using Hist = std::array<float, chaos::kLumaBins>;

// All mass in one bin, or spread between two neighbouring bins.
Hist peak(float bin) {
  Hist h{};
  const int b = static_cast<int>(bin);
  const float f = bin - b;
  h[b] = 1 - f;
  if (b + 1 < chaos::kLumaBins) h[b + 1] = f;
  return h;
}
}  // namespace

TEST_CASE("one histogram jump gives one cut") {
  std::vector<Hist> h;
  for (int i = 0; i < 10; ++i) h.push_back(peak(10 + 0.05f * i));
  for (int i = 0; i < 10; ++i) h.push_back(peak(50 + 0.05f * i));
  CHECK(chaos::detect_cuts(h) == std::vector<int>{10});
}

TEST_CASE("a slow fade gives no cut") {
  std::vector<Hist> h;
  for (int i = 0; i < 60; ++i) h.push_back(peak(10 + 0.5f * i));
  CHECK(chaos::detect_cuts(h).empty());
}

TEST_CASE("a one-frame flash gives no cut") {
  std::vector<Hist> h;
  for (int i = 0; i < 20; ++i) h.push_back(peak(i == 8 ? 60.0f : 10.0f + 0.05f * i));
  CHECK(chaos::detect_cuts(h).empty());
}

TEST_CASE("luma histogram of a flat grey image is one bin") {
  std::vector<std::uint8_t> rgb(4 * 4 * 3, 128);
  const Hist h = chaos::luma_histogram({rgb.data(), 4, 4});
  CHECK(h[32] == 1.0f);
}
