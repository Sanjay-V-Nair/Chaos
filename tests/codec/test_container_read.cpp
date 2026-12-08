#include "codec/container.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <vector>

namespace {
using chaos::Errc;
using chaos::fourcc;

constexpr std::array<chaos::FourCC, 7> kKnown{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM"), fourcc("CNTC"),
                                              fourcc("EVNT"), fourcc("META"), fourcc("RIGS")};

std::vector<std::byte> payload(size_t n, int seed) {
  std::vector<std::byte> v(n);
  for (size_t i = 0; i < n; ++i) v[i] = static_cast<std::byte>(seed + i);
  return v;
}

std::vector<std::byte> sample_file() {
  static const auto skel = payload(5, 1);
  static const auto meta = payload(20, 50);
  std::array<chaos::ChunkIn, 2> in{{{fourcc("SKEL"), chaos::kChunkCritical, skel}, {fourcc("META"), 0, meta}}};
  return chaos::write_container(in);
}

Errc parse_error(const std::vector<std::byte>& file) {
  auto r = chaos::parse_container(file, kKnown);
  REQUIRE_FALSE(r.has_value());
  return r.error().code;
}
}  // namespace

TEST_CASE("round-trip: parse(write(x)) returns same chunks") {
  auto file = sample_file();
  auto r = chaos::parse_container(file, kKnown);
  REQUIRE(r.has_value());
  REQUIRE(r->major == 1);
  REQUIRE(r->minor == 0);
  REQUIRE(r->chunks.size() == 2);
  REQUIRE(r->chunks[0].type == fourcc("SKEL"));
  REQUIRE(r->chunks[0].flags == chaos::kChunkCritical);
  auto skel = payload(5, 1);
  REQUIRE(std::vector<std::byte>(r->chunks[0].payload.begin(), r->chunks[0].payload.end()) == skel);
  REQUIRE(r->find(fourcc("META")) == &r->chunks[1]);
  REQUIRE(r->find(fourcc("SEGM")) == nullptr);
  REQUIRE(r->chunks[1].payload.data() == file.data() + 64 + 16);  // spans point into the file
}

TEST_CASE("empty container parses with no chunks") {
  auto file = chaos::write_container({});
  auto r = chaos::parse_container(file, kKnown);
  REQUIRE(r.has_value());
  REQUIRE(r->chunks.empty());
}

TEST_CASE("higher minor version is accepted") {
  auto file = sample_file();
  file[10] = std::byte{1};
  auto r = chaos::parse_container(file, kKnown);
  REQUIRE(r.has_value());
  REQUIRE(r->minor == 1);
}

TEST_CASE("major 2 is unsupported_version") {
  auto file = sample_file();
  file[8] = std::byte{2};
  REQUIRE(parse_error(file) == Errc::unsupported_version);
}

TEST_CASE("bad signature") {
  auto file = sample_file();
  file[0] = std::byte{0x88};
  REQUIRE(parse_error(file) == Errc::bad_signature);
}

TEST_CASE("file shorter than header is truncated") {
  auto file = sample_file();
  file.resize(15);
  REQUIRE(parse_error(file) == Errc::truncated);
}

TEST_CASE("truncated mid-payload and mid-trailer") {
  auto full = sample_file();
  for (size_t cut : {size_t{1}, size_t{8}, size_t{20}, size_t{40}}) {
    auto file = full;
    file.resize(full.size() - cut);
    REQUIRE(parse_error(file) == Errc::truncated);
  }
}

TEST_CASE("length 0xFFFFFFFF is out_of_range") {
  auto file = sample_file();
  for (int i = 16; i < 20; ++i) file[i] = std::byte{0xFF};
  REQUIRE(parse_error(file) == Errc::out_of_range);
}

TEST_CASE("one flipped payload byte is hash_mismatch") {
  auto file = sample_file();
  file[33] ^= std::byte{0x01};
  REQUIRE(parse_error(file) == Errc::hash_mismatch);
}

TEST_CASE("two SKEL chunks are duplicate_chunk") {
  auto p = payload(3, 0);
  std::array<chaos::ChunkIn, 2> in{{{fourcc("SKEL"), chaos::kChunkCritical, p}, {fourcc("SKEL"), chaos::kChunkCritical, p}}};
  REQUIRE(parse_error(chaos::write_container(in)) == Errc::duplicate_chunk);
}

TEST_CASE("unknown critical chunk fails, unknown ancillary is skipped") {
  auto p = payload(4, 0);
  std::array<chaos::ChunkIn, 2> ancillary{{{fourcc("SKEL"), chaos::kChunkCritical, p}, {fourcc("ZZZZ"), 0, p}}};
  auto ok = chaos::write_container(ancillary);
  auto r = chaos::parse_container(ok, kKnown);
  REQUIRE(r.has_value());
  REQUIRE(r->chunks.size() == 1);
  REQUIRE(r->chunks[0].type == fourcc("SKEL"));

  std::array<chaos::ChunkIn, 1> critical{{{fourcc("ZZZZ"), chaos::kChunkCritical, p}}};
  REQUIRE(parse_error(chaos::write_container(critical)) == Errc::unknown_critical_chunk);
}

TEST_CASE("file cut at a chunk boundary is truncated") {
  auto full = sample_file();
  for (size_t keep : {size_t{16}, size_t{64}, size_t{128}}) {  // header only, after SKEL, after META (END lost)
    auto file = full;
    file.resize(keep);
    REQUIRE(parse_error(file) == Errc::truncated);
  }
}

TEST_CASE("data after END chunk is out_of_range") {
  auto file = sample_file();
  auto extra = chaos::write_container({});  // header + END
  file.insert(file.end(), extra.begin() + 16, extra.end());
  REQUIRE(parse_error(file) == Errc::out_of_range);
}

TEST_CASE("trailing bytes after END are out_of_range") {
  auto file = sample_file();
  file.resize(file.size() + 7, std::byte{0});
  REQUIRE(parse_error(file) == Errc::out_of_range);
}
