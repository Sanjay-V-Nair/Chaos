#include "codec/bytes.h"
#include "codec/clip_v0.h"
#include "codec/container.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <limits>

namespace {
chaos::ClipV0 sample() {
  chaos::ClipV0 c;
  c.bone_names = {"Hips", "Spine", "Head"};
  c.parents = {-1, 0, 1};
  c.offsets = {{0, 0.9f, 0}, {0, 0.1f, 0}, {0, 0.3f, 0}};
  c.rate_hz = 30;
  c.start_s = 0.25;
  c.root = {{0, 0.9f, 0}, {0.01f, 0.9f, 0}};
  c.rotations = {{}, chaos::axis_angle({0, 1, 0}, 0.3f), {}, {}, {}, chaos::axis_angle({1, 0, 0}, -0.2f)};
  c.confidence = {1, 0.5f, 0, 1, 1, 0.2f};
  c.contacts = {3, 1};
  c.meta = "tool=test\n";
  return c;
}

// Builds a container from hand-written SKEL and SEGM payloads (valid hashes).
std::vector<std::byte> container(std::vector<std::byte> skel, std::vector<std::byte> segm) {
  std::array<chaos::ChunkIn, 2> in{{{chaos::fourcc("SKEL"), chaos::kChunkCritical, skel},
                                    {chaos::fourcc("SEGM"), chaos::kChunkCritical, segm}}};
  return chaos::write_container(in);
}

std::vector<std::byte> skel_payload(std::uint16_t bones, std::uint16_t layout = 1) {
  chaos::ByteWriter w;
  w.put(layout);
  w.put(bones);
  for (std::uint16_t j = 0; j < bones; ++j) {
    w.put<std::uint16_t>(1);
    w.put_bytes("j");
    w.put<std::int16_t>(static_cast<std::int16_t>(j) - 1);
    for (int k = 0; k < 3; ++k) w.put(0.1f);
  }
  return w.take();
}

// frames_written frames of root + identity rotations; w is the first quaternion component written.
std::vector<std::byte> segm_payload(std::uint16_t version, std::uint16_t bones, std::uint32_t frames,
                                    size_t frames_written, float w = 1.0f) {
  chaos::ByteWriter out;
  out.put(version);
  out.put(frames);
  out.put(30.0);
  out.put(0.0);
  for (size_t f = 0; f < frames_written; ++f) {
    for (int k = 0; k < 3; ++k) out.put(0.0f);
    for (std::uint16_t b = 0; b < bones; ++b) {
      out.put(w);
      for (int k = 0; k < 3; ++k) out.put(0.0f);
      out.put(1.0f);
    }
  }
  return out.take();
}
}  // namespace

TEST_CASE("rotation clip round-trips bit-exactly") {
  const auto c = sample();
  auto bytes = chaos::encode_clip_v0(c);
  REQUIRE(bytes.has_value());
  auto back = chaos::decode_clip_v0(*bytes);
  REQUIRE(back.has_value());
  REQUIRE(*back == c);
}

TEST_CASE("encoding is deterministic") {
  REQUIRE(chaos::encode_clip_v0(sample()).value() == chaos::encode_clip_v0(sample()).value());
}

TEST_CASE("a non-unit quaternion is invalid_argument") {
  REQUIRE(chaos::decode_clip_v0(container(skel_payload(2), segm_payload(0, 2, 1, 1, 0.9f))).error().code ==
          chaos::Errc::invalid_argument);
  REQUIRE(chaos::decode_clip_v0(container(skel_payload(2), segm_payload(0, 2, 1, 1, NAN))).error().code ==
          chaos::Errc::invalid_argument);
  auto c = sample();
  c.rotations[1].w = 2;
  REQUIRE(chaos::encode_clip_v0(c).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("a Phase 1 SKEL layout is unsupported_version") {
  REQUIRE(chaos::decode_clip_v0(container(skel_payload(1, 0), segm_payload(0, 1, 1, 1))).error().code ==
          chaos::Errc::unsupported_version);
}

TEST_CASE("SEGM frame count larger than payload is out_of_range") {
  auto file = container(skel_payload(2), segm_payload(0, 2, 1000, 2));
  REQUIRE(chaos::decode_clip_v0(file).error().code == chaos::Errc::out_of_range);
}

TEST_CASE("SEGM sized for another bone count is invalid_argument") {
  auto file = container(skel_payload(2), segm_payload(0, 3, 1, 1));
  REQUIRE(chaos::decode_clip_v0(file).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("parent cycle or out-of-range parent is invalid_argument") {
  chaos::ByteWriter w;
  w.put<std::uint16_t>(1);
  w.put<std::uint16_t>(2);
  for (std::int16_t parent : {1, 0}) {  // 0 → 1 → 0
    w.put<std::uint16_t>(1);
    w.put_bytes("a");
    w.put(parent);
    for (int k = 0; k < 3; ++k) w.put(0.0f);
  }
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
  c.rotations.pop_back();
  REQUIRE(chaos::encode_clip_v0(c).error().code == chaos::Errc::invalid_argument);
  c = sample();
  c.parents.push_back(0);
  REQUIRE(chaos::encode_clip_v0(c).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("final: a parent listed after its child is invalid_argument") {
  chaos::ByteWriter w;
  w.put<std::uint16_t>(1);
  w.put<std::uint16_t>(2);
  for (std::int16_t parent : {1, -1}) {
    w.put<std::uint16_t>(1);
    w.put_bytes("a");
    w.put(parent);
    for (int k = 0; k < 3; ++k) w.put(0.0f);
  }
  REQUIRE(chaos::decode_clip_v0(container(w.take(), segm_payload(0, 2, 1, 1))).error().code ==
          chaos::Errc::invalid_argument);
  auto c = sample();
  c.parents = {1, -1, 1};
  REQUIRE(chaos::encode_clip_v0(c).error().code == chaos::Errc::invalid_argument);
}
