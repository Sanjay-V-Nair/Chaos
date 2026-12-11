#include "codec/container.h"
#include "pose2d/detections_io.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstring>

namespace {
chaos::Pose2D person(float x, float score) {
  chaos::Pose2D p{};
  for (int j = 0; j < chaos::kHalpeCount; ++j) p.kp[j] = {x + j, 2.0f * j, 0.5f};
  p.box = {x, 1, x + 50, 200};
  p.box_score = score;
  p.has_3d = score > 0.8f;
  for (int j = 0; j < chaos::kMhrKeypoints; ++j) p.kp3d[j] = {x * 0.01f + j, -0.5f * j, 3.0f + j};
  return p;
}

chaos::DetectionCache sample() {
  chaos::DetectionCache c;
  c.source_hash = "0123456789abcdef";
  c.times = {0.0, 0.033, 0.066};
  c.frames = {{}, {person(10, 0.9f)}, {person(10, 0.9f), person(300, 0.7f)}};
  c.cuts = {2};
  return c;
}

bool same(const chaos::DetectionCache& a, const chaos::DetectionCache& b) {
  if (a.source_hash != b.source_hash || a.times != b.times || a.cuts != b.cuts || a.frames.size() != b.frames.size())
    return false;
  for (size_t f = 0; f < a.frames.size(); ++f) {
    if (a.frames[f].size() != b.frames[f].size()) return false;
    for (size_t i = 0; i < a.frames[f].size(); ++i)
      if (std::memcmp(&a.frames[f][i], &b.frames[f][i], sizeof(chaos::Pose2D)) != 0) return false;
  }
  return true;
}

// Re-wraps a DETS payload in a valid container (correct hashes) after editing it.
std::vector<std::byte> rewrap(std::vector<std::byte> payload) {
  std::array<chaos::ChunkIn, 1> in{{{chaos::fourcc("DETS"), chaos::kChunkCritical, payload}}};
  return chaos::write_container(in);
}

std::vector<std::byte> dets_payload(const std::vector<std::byte>& file) {
  std::array<chaos::FourCC, 1> known{chaos::fourcc("DETS")};
  auto c = chaos::parse_container(file, known).value();
  auto p = c.find(chaos::fourcc("DETS"))->payload;
  return {p.begin(), p.end()};
}
}  // namespace

TEST_CASE("detections round-trip bit-exactly") {
  auto c = sample();
  auto back = chaos::decode_detections(chaos::encode_detections(c));
  REQUIRE(back.has_value());
  REQUIRE(same(c, *back));
}

TEST_CASE("inflated person count is out_of_range") {
  auto payload = dets_payload(chaos::encode_detections(sample()));
  // Header: u16 version, u16 joints, 16-byte hash, u32 frames = 24 bytes; frame 0: f64 time, u16 count.
  payload[24 + 8] = std::byte{0xFF};
  payload[24 + 9] = std::byte{0xFF};
  auto r = chaos::decode_detections(rewrap(payload));
  REQUIRE_FALSE(r.has_value());
  REQUIRE(r.error().code == chaos::Errc::out_of_range);
}

TEST_CASE("wrong joint count is invalid_argument") {
  auto payload = dets_payload(chaos::encode_detections(sample()));
  payload[2] = std::byte{17};
  REQUIRE(chaos::decode_detections(rewrap(payload)).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("missing DETS chunk is missing_chunk") {
  auto r = chaos::decode_detections(chaos::write_container({}));
  REQUIRE(r.error().code == chaos::Errc::missing_chunk);
}

TEST_CASE("a v0 cache (2D only) is unsupported_version, so the project re-analyses") {
  auto payload = dets_payload(chaos::encode_detections(sample()));
  payload[0] = std::byte{0};
  payload[1] = std::byte{0};
  REQUIRE(chaos::decode_detections(rewrap(payload)).error().code == chaos::Errc::unsupported_version);
}

TEST_CASE("a cut index beyond the clip is out_of_range") {
  auto c = sample();
  c.cuts = {7};
  REQUIRE(chaos::decode_detections(chaos::encode_detections(c)).error().code == chaos::Errc::out_of_range);
}
