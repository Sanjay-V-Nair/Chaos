#include "codec/quantize.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <random>

using namespace chaos;

TEST_CASE("segment ranges contain every sample", "[quantize]") {
  std::mt19937 rng(7);
  for (int round = 0; round < 50; ++round) {
    std::uniform_real_distribution<float> any(-10, 10), wide(0.001f, 20);
    const Range clip{any(rng), wide(rng)};
    std::uniform_real_distribution<float> in(clip.min, clip.min + clip.extent);
    std::vector<float> s(20);
    for (float& v : s) v = in(rng);
    const auto [lo, hi] = std::minmax_element(s.begin(), s.end());
    const std::uint8_t mq = quantize_range_min(*lo, clip);
    const Range seg = segment_range(mq, quantize_range_extent(*hi, mq, clip), clip);
    CHECK(seg.min <= *lo);
    CHECK(seg.min + seg.extent >= *hi);
  }
}

TEST_CASE("quantize error is at most half a step", "[quantize]") {
  std::mt19937 rng(11);
  const Range r{-1.5f, 3.25f};
  std::uniform_real_distribution<float> in(r.min, r.min + r.extent);
  for (int bits : {3, 8, 16, 23})
    for (int i = 0; i < 1000; ++i) {
      const float v = in(rng);
      const double step = r.extent / ((1u << bits) - 1);
      CHECK(std::abs(dequantize(quantize(v, r, bits), r, bits) - v) <= step / 2 + 1e-6);
    }
  CHECK(dequantize(quantize(4.0f, {4.0f, 0}, 8), {4.0f, 0}, 8) == 4.0f);  // zero extent decodes to min
}

TEST_CASE("bits round-trip through the packer", "[quantize]") {
  std::mt19937 rng(3);
  std::vector<std::pair<std::uint32_t, int>> values;
  BitWriter w;
  for (int i = 0; i < 200; ++i) {
    const int bits = kBitRates[1 + rng() % 15];
    const std::uint32_t v = rng() & ((1u << bits) - 1);
    values.emplace_back(v, bits);
    w.put(v, bits);
  }
  const auto bytes = w.take();
  BitReader r(bytes);
  for (auto [v, bits] : values) CHECK(r.get(bits) == v);
  CHECK_FALSE(r.get(23).has_value());
}
