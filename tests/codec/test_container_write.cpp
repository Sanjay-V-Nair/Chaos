#include "codec/container.h"
#include "core/file_io.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <vector>

#define XXH_INLINE_ALL
#include <xxhash.h>

namespace {
std::vector<std::byte> bytes(std::initializer_list<int> v) {
  std::vector<std::byte> out;
  for (int x : v) out.push_back(static_cast<std::byte>(x));
  return out;
}
std::uint64_t u64_at(const std::vector<std::byte>& b, size_t off) {
  std::uint64_t v = 0;
  for (int i = 7; i >= 0; --i) v = (v << 8) | std::to_integer<std::uint64_t>(b[off + i]);
  return v;
}
std::vector<std::byte> golden_chunks_bytes() {
  std::vector<std::byte> abc = bytes({'a', 'b', 'c'});
  std::vector<std::byte> meta(20);
  for (int i = 0; i < 20; ++i) meta[i] = static_cast<std::byte>(i);
  std::array<chaos::ChunkIn, 2> in{{
      {chaos::fourcc("SKEL"), chaos::kChunkCritical, abc},
      {chaos::fourcc("META"), 0, meta},
  }};
  return chaos::write_container(in);
}
}  // namespace

TEST_CASE("empty container is the header plus the END chunk") {
  auto out = chaos::write_container({});
  REQUIRE(out.size() == 48);
  REQUIRE(std::vector<std::byte>(out.begin(), out.begin() + 32) ==
          bytes({0x89, 'C', 'H', 'A', 'O', 'S', 0x0D, 0x0A, 1, 0, 0, 0, 0, 0, 0, 0,
                 0, 0, 0, 0, 'E', 'N', 'D', ' ', 1, 0, 0, 0, 0, 0, 0, 0}));
  REQUIRE(u64_at(out, 32) == XXH64(out.data() + 16, 16, 0));
}

TEST_CASE("chunk header, padding and trailer are aligned") {
  auto payload = bytes({10, 11, 12, 13, 14});
  std::array<chaos::ChunkIn, 1> in{{{chaos::fourcc("SKEL"), chaos::kChunkCritical, payload}}};
  auto out = chaos::write_container(in);
  REQUIRE(out.size() == 64 + 32);  // + END chunk
  REQUIRE(std::vector<std::byte>(out.begin() + 16, out.begin() + 32) ==
          bytes({5, 0, 0, 0, 'S', 'K', 'E', 'L', 1, 0, 0, 0, 0, 0, 0, 0}));
  REQUIRE(std::vector<std::byte>(out.begin() + 32, out.begin() + 37) == payload);
  for (size_t i = 37; i < 48; ++i) REQUIRE(out[i] == std::byte{0});
  REQUIRE(u64_at(out, 48) == XXH64(out.data() + 16, 21, 0));
  REQUIRE(u64_at(out, 56) == 0);
}

TEST_CASE("zero-length payload still gets header and trailer") {
  std::array<chaos::ChunkIn, 1> in{{{chaos::fourcc("META"), 0, {}}}};
  REQUIRE(chaos::write_container(in).size() == 16 + 32 + 32);
}

TEST_CASE("output is byte-identical to golden file") {
  auto golden = chaos::read_file(CHAOS_TEST_DATA_DIR "/golden/two_chunks.chaos");
  REQUIRE(golden.has_value());
  REQUIRE(golden_chunks_bytes() == *golden);
}

TEST_CASE("same input twice gives identical bytes") {
  REQUIRE(golden_chunks_bytes() == golden_chunks_bytes());
}
