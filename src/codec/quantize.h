#pragma once

// Codec v1 building blocks (spec §10.3): the bit-rate ladder, range reduction and bit packing.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace chaos {

// Bit-rate index (stored as 4 bits) → bits per component. 0: one value per segment; 23: no segment range.
inline constexpr std::array<std::uint8_t, 16> kBitRates{0, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 23};

struct Range {
  float min, extent;
};

// Segment ranges are stored as 8-bit fractions of the clip range: min rounded down, extent rounded up, so the
// rebuilt range always contains the samples.
std::uint8_t quantize_range_min(float v, Range clip);
std::uint8_t quantize_range_extent(float max, std::uint8_t min_q, Range clip);
Range segment_range(std::uint8_t min_q, std::uint8_t ext_q, Range clip);

// bits 1..23. Values outside r clamp to it; an extent of 0 decodes to r.min.
std::uint32_t quantize(float v, Range r, int bits);
float dequantize(std::uint32_t q, Range r, int bits);

class BitWriter {
 public:
  void put(std::uint32_t v, int bits);  // least-significant bit first
  std::vector<std::byte> take();        // padded to a whole byte

 private:
  std::vector<std::byte> out_;
  std::uint64_t acc_ = 0;
  int used_ = 0;
};

class BitReader {
 public:
  explicit BitReader(std::span<const std::byte> in) : in_(in) {}
  std::optional<std::uint32_t> get(int bits);  // nullopt past the end

 private:
  std::span<const std::byte> in_;
  std::size_t bit_ = 0;
};

}  // namespace chaos
