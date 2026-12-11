#include "codec/quantize.h"

#include <algorithm>
#include <cmath>

namespace chaos {

Range segment_range(std::uint8_t min_q, std::uint8_t ext_q, Range clip) {
  return {static_cast<float>(clip.min + min_q / 255.0 * clip.extent), static_cast<float>(ext_q / 255.0 * clip.extent)};
}

std::uint8_t quantize_range_min(float v, Range clip) {
  if (!(clip.extent > 0)) return 0;
  int q = std::clamp(static_cast<int>(std::floor((v - static_cast<double>(clip.min)) / clip.extent * 255)), 0, 255);
  while (q > 0 && segment_range(static_cast<std::uint8_t>(q), 0, clip).min > v) --q;  // float rounding
  return static_cast<std::uint8_t>(q);
}

std::uint8_t quantize_range_extent(float max, std::uint8_t min_q, Range clip) {
  if (!(clip.extent > 0)) return 0;
  const float lo = segment_range(min_q, 0, clip).min;
  int q = std::clamp(static_cast<int>(std::ceil((max - static_cast<double>(lo)) / clip.extent * 255)), 0, 255);
  while (q < 255) {  // float rounding
    const Range r = segment_range(min_q, static_cast<std::uint8_t>(q), clip);
    if (r.min + r.extent >= max) break;
    ++q;
  }
  return static_cast<std::uint8_t>(q);
}

std::uint32_t quantize(float v, Range r, int bits) {
  if (!(r.extent > 0)) return 0;
  const double t = std::clamp((v - static_cast<double>(r.min)) / r.extent, 0.0, 1.0);
  return static_cast<std::uint32_t>(std::lround(t * ((1u << bits) - 1)));
}

float dequantize(std::uint32_t q, Range r, int bits) {
  return static_cast<float>(r.min + static_cast<double>(q) / ((1u << bits) - 1) * r.extent);
}

void BitWriter::put(std::uint32_t v, int bits) {
  acc_ |= static_cast<std::uint64_t>(v & ((1u << bits) - 1)) << used_;
  used_ += bits;
  while (used_ >= 8) {
    out_.push_back(static_cast<std::byte>(acc_ & 0xFF));
    acc_ >>= 8;
    used_ -= 8;
  }
}

std::vector<std::byte> BitWriter::take() {
  if (used_ > 0) out_.push_back(static_cast<std::byte>(acc_ & 0xFF));
  acc_ = 0;
  used_ = 0;
  return std::move(out_);
}

std::optional<std::uint32_t> BitReader::get(int bits) {
  if (bit_ + static_cast<std::size_t>(bits) > in_.size() * 8) return std::nullopt;
  std::uint32_t v = 0;
  for (int i = 0; i < bits; ++i, ++bit_)
    v |= static_cast<std::uint32_t>((static_cast<unsigned>(in_[bit_ / 8]) >> (bit_ % 8)) & 1u) << i;
  return v;
}

}  // namespace chaos
