#include "codec/bytes.h"
#include "codec/clip_v0.h"
#include "codec/container.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace {
chaos::ClipV0 sample() {
  chaos::ClipV0 c;
  c.joint_names = {"hip", "spine", "head"};
  c.parents = {-1, 0, 1};
  c.times = {0.0, 0.0333, 0.0667};
  for (int i = 0; i < 3 * 3 * 3; ++i) c.positions.push_back(0.1f * i);
  c.positions[4] = std::numeric_limits<float>::quiet_NaN();
  c.confidence = {1, 0.5f, 0, 1, 1, 1, 0.2f, 0.3f, 0.4f};
  c.meta = "tool=test\n";
  return c;
}

bool bits_equal(const std::vector<float>& a, const std::vector<float>& b) {
  return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

// Builds a container from hand-written SKEL and SEGM payloads (valid hashes).
std::vector<std::byte> container(std::vector<std::byte> skel, std::vector<std::byte> segm) {
  std::array<chaos::ChunkIn, 2> in{{{chaos::fourcc("SKEL"), chaos::kChunkCritical, skel},
                                    {chaos::fourcc("SEGM"), chaos::kChunkCritical, segm}}};
  return chaos::write_container(in);
}

std::vector<std::byte> skel_payload(std::uint16_t joints) {
  chaos::ByteWriter w;
  w.put<std::uint16_t>(0);
  w.put(joints);
  for (std::uint16_t j = 0; j < joints; ++j) {
    w.put<std::int16_t>(static_cast<std::int16_t>(j) - 1);
    w.put<std::uint8_t>(1);
    w.put_bytes("j");
  }
  return w.take();
}

std::vector<std::byte> segm_payload(std::uint16_t version, std::uint16_t joints, std::uint32_t frames, size_t frames_written) {
  chaos::ByteWriter w;
  w.put(version);
  w.put(joints);
  w.put(frames);
  for (size_t f = 0; f < frames_written; ++f) w.put(0.1 * f);
  for (size_t i = 0; i < frames_written * joints * 4; ++i) w.put(0.0f);
  return w.take();
}
}  // namespace

TEST_CASE("clip round-trips bit-exactly, including NaN payload bits") {
  auto c = sample();
  auto bytes = chaos::encode_clip_v0(c);
  REQUIRE(bytes.has_value());
  auto back = chaos::decode_clip_v0(*bytes);
  REQUIRE(back.has_value());
  REQUIRE(back->joint_names == c.joint_names);
  REQUIRE(back->parents == c.parents);
  REQUIRE(back->times == c.times);
  REQUIRE(bits_equal(back->positions, c.positions));
  REQUIRE(bits_equal(back->confidence, c.confidence));
  REQUIRE(back->meta == c.meta);
}

TEST_CASE("encoding is deterministic") {
  REQUIRE(chaos::encode_clip_v0(sample()).value() == chaos::encode_clip_v0(sample()).value());
}

TEST_CASE("SEGM frame count larger than payload is out_of_range") {
  auto file = container(skel_payload(2), segm_payload(0, 2, 1000, 2));
  REQUIRE(chaos::decode_clip_v0(file).error().code == chaos::Errc::out_of_range);
}

TEST_CASE("joint count mismatch is invalid_argument") {
  auto file = container(skel_payload(2), segm_payload(0, 3, 1, 1));
  REQUIRE(chaos::decode_clip_v0(file).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("parent cycle or out-of-range parent is invalid_argument") {
  chaos::ByteWriter w;
  w.put<std::uint16_t>(0);
  w.put<std::uint16_t>(2);
  w.put<std::int16_t>(1);  // 0 → 1 → 0
  w.put<std::uint8_t>(1);
  w.put_bytes("a");
  w.put<std::int16_t>(0);
  w.put<std::uint8_t>(1);
  w.put_bytes("b");
  auto file = container(w.take(), segm_payload(0, 2, 1, 1));
  REQUIRE(chaos::decode_clip_v0(file).error().code == chaos::Errc::invalid_argument);

  auto c = sample();
  c.parents[2] = 7;
  REQUIRE(chaos::encode_clip_v0(c).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("missing SEGM is missing_chunk") {
  auto skel = skel_payload(1);
  std::array<chaos::ChunkIn, 1> in{{{chaos::fourcc("SKEL"), chaos::kChunkCritical, skel}}};
  REQUIRE(chaos::decode_clip_v0(chaos::write_container(in)).error().code == chaos::Errc::missing_chunk);
}

TEST_CASE("codec version 1 is unsupported_version") {
  auto file = container(skel_payload(1), segm_payload(1, 1, 1, 1));
  REQUIRE(chaos::decode_clip_v0(file).error().code == chaos::Errc::unsupported_version);
}

TEST_CASE("mismatched vector sizes refuse to encode") {
  auto c = sample();
  c.positions.pop_back();
  REQUIRE(chaos::encode_clip_v0(c).error().code == chaos::Errc::invalid_argument);
  c = sample();
  c.parents.push_back(0);
  REQUIRE(chaos::encode_clip_v0(c).error().code == chaos::Errc::invalid_argument);
}
