#include "codec/bytes.h"
#include "codec/clip_codec.h"
#include "codec/container.h"
#include "codec/error_metric.h"
#include "core/file_io.h"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <string>

using namespace chaos;

namespace {

// A walk-like clip: bone b's parent is (b − 1) / 2; every 4th bone holds still, every 3rd stays at identity,
// the rest swing with phase-shifted sines; the root walks forward at 1 m/s and bobs.
Clip walk(std::size_t frames, std::size_t bones = 22) {
  Clip c;
  for (std::size_t b = 0; b < bones; ++b) {
    c.bone_names.push_back("bone" + std::to_string(b));
    c.parents.push_back(b == 0 ? -1 : static_cast<std::int16_t>((b - 1) / 2));
    c.offsets.push_back(b == 0 ? Vec3{0, 0.9f, 0} : Vec3{0.05f * static_cast<float>(b % 3), 0.12f, 0.02f});
  }
  c.rate_hz = 30;
  c.start_s = 0.5;
  for (std::size_t f = 0; f < frames; ++f) {
    const float t = static_cast<float>(f) / 30;
    c.root.push_back({0.01f * std::sin(3 * t), 0.9f + 0.02f * std::sin(6 * t), t});
    for (std::size_t b = 0; b < bones; ++b) {
      const float phase = static_cast<float>(b);
      Quat q{};
      if (b % 4 == 0) q = axis_angle({1, 0, 0}, 0.2f);
      else if (b % 3 != 0) q = axis_angle(normalize(Vec3{1, phase, 0.5f}), 0.6f * std::sin(2 * t + phase));
      c.rotations.push_back(q);
      c.confidence.push_back(0.5f + 0.5f * std::sin(t + phase) * std::sin(t + phase));
    }
    c.contacts.push_back(static_cast<std::uint8_t>(f % 4));
  }
  c.meta = "tool=test\n";
  return c;
}

float worst_error(const Clip& raw, const Clip& back) {
  std::vector<float> err(raw.parents.size());
  bone_errors(raw, back.root, back.rotations, 0, raw.frames(), 0.03f, err);
  float worst = 0;
  for (float e : err) worst = std::max(worst, e);
  return worst;
}

void check_round_trip(const Clip& c, const CodecSettings& s = {}) {
  const auto bytes = encode_clip(c, s);
  REQUIRE(bytes.has_value());
  const auto back = decode_clip(*bytes);
  REQUIRE(back.has_value());
  CHECK(back->bone_names == c.bone_names);
  CHECK(back->parents == c.parents);
  CHECK(back->offsets == c.offsets);
  CHECK(back->rate_hz == c.rate_hz);
  CHECK(back->start_s == c.start_s);
  CHECK(back->contacts == c.contacts);
  CHECK(back->meta == c.meta);
  REQUIRE(back->confidence.size() == c.confidence.size());
  for (std::size_t i = 0; i < c.confidence.size(); ++i) CHECK(std::fabs(back->confidence[i] - c.confidence[i]) <= 1.0f / 510 + 1e-6f);
  CHECK(worst_error(c, *back) <= 1e-4f);
}

// Re-wraps a file after changing one chunk's payload, so hashes stay valid.
std::vector<std::byte> rewrap(std::span<const std::byte> file, FourCC type, const std::function<void(std::vector<std::byte>&)>& edit) {
  const std::array<FourCC, 5> known{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM"), fourcc("CNTC"), fourcc("CONF")};
  auto c = parse_container(file, known);
  REQUIRE(c.has_value());
  std::vector<std::vector<std::byte>> payloads;
  for (const auto& ch : c->chunks) {
    payloads.emplace_back(ch.payload.begin(), ch.payload.end());
    if (ch.type == type) edit(payloads.back());
  }
  std::vector<ChunkIn> in;
  for (std::size_t i = 0; i < c->chunks.size(); ++i) in.push_back({c->chunks[i].type, c->chunks[i].flags, payloads[i]});
  return write_container(in);
}

template <class T> void poke(std::vector<std::byte>& p, std::size_t at, T v) { std::memcpy(p.data() + at, &v, sizeof v); }
template <class T> T peek(std::span<const std::byte> p, std::size_t at) {
  T v;
  std::memcpy(&v, p.data() + at, sizeof v);
  return v;
}

std::span<const std::byte> segm_of(const Container& c) { return c.find(fourcc("SEGM"))->payload; }

constexpr std::size_t kSegmCountAt = 24, kRangesAt = 28;  // u16 codec, u32 F, f64, f64, u16 A, u32 S

}  // namespace

TEST_CASE("codec v1 round-trips a synthetic walk within 0.01 cm", "[codec]") { check_round_trip(walk(90)); }

TEST_CASE("short and ragged clips round-trip", "[codec]") {
  for (std::size_t frames : {1u, 15u, 16u, 17u}) check_round_trip(walk(frames));
}

TEST_CASE("constant and default tracks go to TRAK", "[codec]") {
  Clip c = walk(40, 6);
  for (std::size_t f = 0; f < c.frames(); ++f) {
    c.root[f] = {0, 0.9f, 0};
    for (std::size_t b = 0; b < 6; ++b) c.rotations[f * 6 + b] = b == 3 ? axis_angle({0, 1, 0}, 0.01f * static_cast<float>(f)) : Quat{};
  }
  const auto bytes = encode_clip(c).value();
  const std::array<FourCC, 4> known{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM"), fourcc("CONF")};
  const auto parsed = parse_container(bytes, known).value();
  CHECK(peek<std::uint16_t>(segm_of(parsed), 22) == 1);  // animated track count
  check_round_trip(c);
}

TEST_CASE("encoding is deterministic", "[codec]") { CHECK(encode_clip(walk(50)).value() == encode_clip(walk(50)).value()); }

TEST_CASE("hostile SEGM fields are rejected before allocation", "[codec]") {
  const auto good = encode_clip(walk(40)).value();
  const std::array<FourCC, 3> known{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM")};
  // Ranges: 32 bytes per animated bone (x y z w), 24 for the animated root translation, then segment offsets.
  const auto a = peek<std::uint16_t>(segm_of(parse_container(good, known).value()), 22);
  const auto code = [&](const std::function<void(std::vector<std::byte>&)>& edit) {
    return decode_clip(rewrap(good, fourcc("SEGM"), edit)).error().code;
  };
  CHECK(code([](auto& p) { poke<std::uint32_t>(p, 2, 1u << 31); }) == Errc::out_of_range);
  CHECK(code([&](auto& p) { poke<std::uint32_t>(p, kRangesAt + 32u * a - 8u, 0xFFFFFF00u); }) == Errc::out_of_range);
  CHECK(code([](auto& p) { poke<std::uint32_t>(p, kSegmCountAt, 7); }) == Errc::invalid_argument);
  CHECK(code([](auto& p) { p.resize(p.size() - 9); }) == Errc::out_of_range);
}

TEST_CASE("a v0 file is unsupported_version", "[codec]") {
  const auto good = encode_clip(walk(2)).value();
  const auto v0 = rewrap(good, fourcc("SEGM"), [](auto& p) { poke<std::uint16_t>(p, 0, 0); });
  const auto r = decode_clip(v0);
  REQUIRE_FALSE(r.has_value());
  CHECK(r.error().code == Errc::unsupported_version);
  CHECK(r.error().message.find("re-bake") != std::string::npos);
}

TEST_CASE("a non-unit quaternion refuses to encode", "[codec]") {
  Clip c = walk(3);
  c.rotations[4].w = 2;
  CHECK(encode_clip(c).error().code == Errc::invalid_argument);
}

TEST_CASE("greedy rates shrink a walk's samples to under 45% of the 23-bit size", "[codec]") {
  const Clip c = walk(90);
  const std::array<FourCC, 6> known{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM"), fourcc("CONF"), fourcc("CNTC"), fourcc("META")};
  const auto greedy = encode_clip(c).value(), full = encode_clip(c, {.force_max_bits = true}).value();
  const auto g = segm_of(parse_container(greedy, known).value()).size(), f = segm_of(parse_container(full, known).value()).size();
  INFO("SEGM greedy " << g << " bytes, 23-bit " << f << " bytes");
  CHECK(g < f * 45 / 100);
  check_round_trip(c);
}

TEST_CASE("a half-turn sweep stays within 0.01 cm", "[codec]") {
  Clip c = walk(60);
  for (std::size_t f = 0; f < 60; ++f) c.rotations[f * 22 + 5] = axis_angle({0, 1, 0}, 3.14159265f * static_cast<float>(f) / 59);
  check_round_trip(c);
}

TEST_CASE("a two-root forest stays within 0.01 cm", "[codec]") {
  Clip c = walk(48);
  c.parents[11] = -1;
  c.offsets[11] = {0.4f, 1.1f, -0.2f};
  check_round_trip(c);
}

TEST_CASE("a root travelling 50 m stays within 0.01 cm", "[codec]") {
  Clip c = walk(80);
  for (std::size_t f = 0; f < 80; ++f) c.root[f].z = 50.0f * static_cast<float>(f) / 79;
  check_round_trip(c);
}


namespace {
// Fixed 4-bone, 20-frame clip for the golden file: literal values only, so it never changes.
Clip golden_clip() {
  Clip c;
  c.bone_names = {"Hips", "Spine", "LeftLeg", "RightLeg"};
  c.parents = {-1, 0, 0, 0};
  c.offsets = {{0, 0.9f, 0}, {0, 0.1f, 0}, {0.1f, -0.05f, 0}, {-0.1f, -0.05f, 0}};
  c.rate_hz = 30;
  c.start_s = 0;
  for (int f = 0; f < 20; ++f) {
    const float k = static_cast<float>(f) / 19;
    c.root.push_back({0, 0.9f, 0.05f * static_cast<float>(f)});
    c.rotations.push_back(Quat{});
    c.rotations.push_back(normalize(Quat{1, 0.05f * k, 0, 0}));
    c.rotations.push_back(normalize(Quat{1, 0.3f * k, 0, 0}));
    c.rotations.push_back(normalize(Quat{1, -0.3f * k, 0, 0}));
    for (int b = 0; b < 4; ++b) c.confidence.push_back(1.0f);
    c.contacts.push_back(f < 10 ? 1 : 2);
  }
  c.meta = "tool=golden\n";
  return c;
}
}  // namespace

TEST_CASE("v1 golden decodes and re-encodes byte-for-byte", "[codec]") {
  const auto path = CHAOS_TEST_DATA_DIR "/golden/clip_v1.chaos";
  const auto bytes = encode_clip(golden_clip()).value();
  if (std::getenv("CHAOS_WRITE_GOLDEN")) REQUIRE(write_file_atomic(path, bytes).has_value());
  const auto golden = read_file(path);
  REQUIRE(golden.has_value());
  CHECK(bytes == *golden);
  const auto back = decode_clip(*golden);
  REQUIRE(back.has_value());
  CHECK(worst_error(golden_clip(), *back) <= 1e-4f);
}

// A 10-bone chain, 0.12 m per bone, every bone gently swinging.
Clip chain(std::size_t frames, std::size_t bones = 10) {
  Clip c;
  for (std::size_t b = 0; b < bones; ++b) {
    c.bone_names.push_back("b" + std::to_string(b));
    c.parents.push_back(static_cast<std::int16_t>(b) - 1);
    c.offsets.push_back(b == 0 ? Vec3{0, 1, 0} : Vec3{0, 0.12f, 0});
  }
  c.rate_hz = 30;
  for (std::size_t f = 0; f < frames; ++f) {
    const float t = static_cast<float>(f) / 30;
    c.root.push_back({0, 1, 0.1f * t});
    for (std::size_t b = 0; b < bones; ++b)
      c.rotations.push_back(b == 0 ? Quat{} : axis_angle({1, 0, 0}, 0.2f * std::sin(t + static_cast<float>(b))));
    c.confidence.insert(c.confidence.end(), bones, 1.0f);
    c.contacts.push_back(0);
  }
  return c;
}

TEST_CASE("a turned-around root with a wobbling axis stays within 0.01 cm", "[codec]") {
  for (const float w : {3e-4f, 1e-4f, 0.0f}) {
    Clip c = chain(64);
    for (std::size_t f = 0; f < 64; ++f) {
      const float t = static_cast<float>(f) / 30;
      const Vec3 axis = normalize(Vec3{0.1f * std::sin(3 * t), 1, 0.1f * std::cos(2 * t)}) * std::sqrt(1 - w * w);
      c.rotations[f * 10] = Quat{w, axis.x, axis.y, axis.z};
    }
    INFO("w = " << w);
    check_round_trip(c);
  }
}

TEST_CASE("a root turning a full circle with some pitch stays within 0.01 cm", "[codec]") {
  Clip c = chain(96);
  for (std::size_t f = 0; f < 96; ++f) {
    const float t = static_cast<float>(f) / 30;
    c.rotations[f * 10] = axis_angle({0, 1, 0}, 6.2831853f * static_cast<float>(f) / 95) * axis_angle({1, 0, 0}, 0.15f * std::sin(4 * t));
  }
  check_round_trip(c);
}

TEST_CASE("a long chain of slightly bent held bones stays within 0.01 cm", "[codec]") {
  Clip c = chain(32, 30);
  const auto reach = bone_reach(c.parents, c.offsets, 0.03f);
  for (std::size_t f = 0; f < 32; ++f)
    for (std::size_t b = 0; b < 30; ++b) c.rotations[f * 30 + b] = axis_angle({1, 0, 0}, 0.9f * 0.1f * 1e-4f / reach[b]);
  check_round_trip(c);
}

TEST_CASE("quaternions just inside the unit tolerance encode", "[codec]") {
  Clip c = chain(32, 8);
  for (Quat& q : c.rotations) q = Quat{q.w * 1.0008f, q.x * 1.0008f, q.y * 1.0008f, q.z * 1.0008f};
  const auto bytes = encode_clip(c);
  REQUIRE(bytes.has_value());
  Clip unit = c;
  for (Quat& q : unit.rotations) q = normalize(q);
  CHECK(worst_error(unit, decode_clip(*bytes).value()) <= 1e-4f);
}

TEST_CASE("a clip no rate can encode fails at once", "[codec]") {
  Clip c = walk(1024, 60);
  for (std::size_t f = 0; f < 1024; ++f) c.root[f].x = 1e30f * std::sin(0.37f * static_cast<float>(f));
  const auto start = std::chrono::steady_clock::now();
  CHECK_FALSE(encode_clip(c).has_value());
  CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(5));
}

namespace {
// A rig clip: the walk on a 3-bone rig whose map points canonical bones 0 and 2 at rig bones 0 and 2.
RigMotion small_rig_motion(std::size_t frames) {
  RigMotion r;
  r.clip = chain(frames, 3);
  r.map.assign(22, -1);
  r.map[0] = 0;
  r.map[2] = 2;
  return r;
}

std::vector<std::byte> payload_of(std::span<const std::byte> file, FourCC type) {
  const std::array<FourCC, 7> known{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM"), fourcc("CONF"), fourcc("CNTC"), fourcc("META"), fourcc("RIGS")};
  const auto c = parse_container(file, known).value();
  const auto p = c.find(type)->payload;
  return {p.begin(), p.end()};
}

// Re-wraps `file` with RIGS replaced by `rigs`.
std::vector<std::byte> with_rigs(std::span<const std::byte> file, std::vector<std::byte> rigs) {
  const std::array<FourCC, 7> known{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM"), fourcc("CONF"), fourcc("CNTC"), fourcc("META"), fourcc("RIGS")};
  const auto c = parse_container(file, known).value();
  std::vector<std::vector<std::byte>> payloads;
  std::vector<ChunkIn> in;
  for (const auto& ch : c.chunks) payloads.emplace_back(ch.type == fourcc("RIGS") ? rigs : std::vector<std::byte>(ch.payload.begin(), ch.payload.end()));
  for (std::size_t i = 0; i < c.chunks.size(); ++i) in.push_back({c.chunks[i].type, c.chunks[i].flags, payloads[i]});
  return write_container(in);
}
}  // namespace

TEST_CASE("RIGS round-trips the rig clip within 0.01 cm and the map exactly", "[codec]") {
  const RigMotion rig = small_rig_motion(40);
  const auto bytes = encode_clip(walk(40), {}, &rig);
  REQUIRE(bytes.has_value());
  const auto back = decode_rig(*bytes);
  REQUIRE(back.has_value());
  REQUIRE(back->has_value());
  CHECK((*back)->map == rig.map);
  CHECK((*back)->clip.bone_names == rig.clip.bone_names);
  CHECK(worst_error(rig.clip, (*back)->clip) <= 1e-4f);
}

TEST_CASE("decode_clip ignores RIGS and a file without RIGS has no rig", "[codec]") {
  const RigMotion rig = small_rig_motion(20);
  const Clip c = walk(20);
  const auto bytes = encode_clip(c, {}, &rig).value();
  const auto back = decode_clip(bytes);
  REQUIRE(back.has_value());
  CHECK(back->bone_names == c.bone_names);
  const auto none = decode_rig(encode_clip(c).value());
  REQUIRE(none.has_value());
  CHECK_FALSE(none->has_value());
}

TEST_CASE("hostile RIGS fails decode_rig but not decode_clip", "[codec]") {
  const RigMotion rig = small_rig_motion(20);
  const auto good = encode_clip(walk(20), {}, &rig).value();
  const auto rigs = payload_of(good, fourcc("RIGS"));
  const auto check = [&](std::vector<std::byte> p) {
    const auto file = with_rigs(good, std::move(p));
    CHECK(decode_clip(file).has_value());
    CHECK_FALSE(decode_rig(file).has_value());
  };
  auto broken = rigs;
  broken[4 + 22 * 2 + 4 + 40] ^= std::byte{0x5A};  // a byte inside the inner file's first chunk
  check(broken);
  auto past = rigs;
  poke<std::int16_t>(past, 4, 3);  // canonical 0 → rig bone 3 of 3
  check(past);
  auto size = rigs;
  poke<std::uint32_t>(size, 4 + 22 * 2, 0xFFFFFFF0u);
  check(size);
  check({});
}
