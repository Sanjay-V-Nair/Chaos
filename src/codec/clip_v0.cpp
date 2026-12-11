#include "codec/clip_v0.h"

#include "codec/bytes.h"
#include "codec/container.h"

#include <array>
#include <cmath>

namespace chaos {
namespace {

constexpr FourCC kSkel = fourcc("SKEL");
constexpr FourCC kSegm = fourcc("SEGM");
constexpr FourCC kCntc = fourcc("CNTC");
constexpr FourCC kMeta = fourcc("META");
constexpr std::uint16_t kSkelLayout = 1;  // 0 was Phase 1's joint-position layout
constexpr std::uint16_t kSegmCodec = 0;   // raw floats
constexpr float kUnitTolerance = 1e-3f;

std::unexpected<Error> fail(Errc code, std::string message) {
  return std::unexpected(make_error(code, ".chaos v0: " + std::move(message)));
}

// Every parent is -1 or an earlier bone: a forest with parents before children, checked in O(n).
bool valid_forest(std::span<const std::int16_t> parents) {
  for (size_t b = 0; b < parents.size(); ++b)
    if (parents[b] < -1 || parents[b] >= static_cast<std::int64_t>(b)) return false;
  return true;
}

bool finite(Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

bool unit(Quat q) {
  return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::fabs(1 - std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z)) <= kUnitTolerance;
}

// Shared by encoder and decoder: everything except sizes.
Result<void> validate_values(const ClipV0& c) {
  if (!(c.rate_hz > 0) || !std::isfinite(c.rate_hz) || !std::isfinite(c.start_s))
    return fail(Errc::invalid_argument, "rate must be positive and start finite");
  for (Vec3 v : c.offsets)
    if (!finite(v)) return fail(Errc::invalid_argument, "non-finite bone offset");
  for (Vec3 v : c.root)
    if (!finite(v)) return fail(Errc::invalid_argument, "non-finite root position");
  for (Quat q : c.rotations)
    if (!unit(q)) return fail(Errc::invalid_argument, "rotation is not a unit quaternion");
  for (float v : c.confidence)
    if (!std::isfinite(v)) return fail(Errc::invalid_argument, "non-finite confidence");
  return {};
}

void put(ByteWriter& w, Vec3 v) {
  w.put(v.x);
  w.put(v.y);
  w.put(v.z);
}

Vec3 get_vec3(ByteReader& r) {
  const float x = r.get<float>(), y = r.get<float>(), z = r.get<float>();
  return {x, y, z};
}

}  // namespace

Result<std::vector<std::byte>> encode_clip_v0(const ClipV0& c) {
  const size_t bones = c.bone_names.size(), frames = c.frames();
  if (bones == 0 || bones > 0xFFFF || c.parents.size() != bones || c.offsets.size() != bones)
    return fail(Errc::invalid_argument, "bone names, parents and offsets must match, 1–65535 bones");
  if (frames > 0xFFFFFFFFu || c.rotations.size() != frames * bones || c.confidence.size() != frames * bones ||
      c.contacts.size() != frames)
    return fail(Errc::invalid_argument, "rotations/confidence/contacts do not match frames × bones");
  if (!valid_forest(c.parents)) return fail(Errc::invalid_argument, "parents do not form a tree");
  for (const auto& name : c.bone_names)
    if (name.size() > 0xFFFF) return fail(Errc::invalid_argument, "bone name longer than 65535 bytes");
  if (auto ok = validate_values(c); !ok) return std::unexpected(ok.error());

  ByteWriter skel;
  skel.put(kSkelLayout);
  skel.put(static_cast<std::uint16_t>(bones));
  for (size_t b = 0; b < bones; ++b) {
    skel.put(static_cast<std::uint16_t>(c.bone_names[b].size()));
    skel.put_bytes(c.bone_names[b]);
    skel.put(c.parents[b]);
    put(skel, c.offsets[b]);
  }
  ByteWriter segm;
  segm.put(kSegmCodec);
  segm.put(static_cast<std::uint32_t>(frames));
  segm.put(c.rate_hz);
  segm.put(c.start_s);
  for (size_t f = 0; f < frames; ++f) {
    put(segm, c.root[f]);
    for (size_t b = 0; b < bones; ++b) {
      const Quat q = c.rotations[f * bones + b];
      segm.put(q.w);
      segm.put(q.x);
      segm.put(q.y);
      segm.put(q.z);
      segm.put(c.confidence[f * bones + b]);
    }
  }
  ByteWriter cntc;
  cntc.put(static_cast<std::uint32_t>(frames));
  for (std::uint8_t v : c.contacts) cntc.put(v);

  const std::vector<std::byte> s = skel.take(), g = segm.take(), k = cntc.take();
  std::span<const std::byte> meta(reinterpret_cast<const std::byte*>(c.meta.data()), c.meta.size());
  std::array<ChunkIn, 4> chunks{
      {{kSkel, kChunkCritical, s}, {kSegm, kChunkCritical, g}, {kCntc, 0, k}, {kMeta, 0, meta}}};
  return write_container(chunks);
}

Result<ClipV0> decode_clip_v0(std::span<const std::byte> file) {
  std::array<FourCC, 4> known{kSkel, kSegm, kCntc, kMeta};
  auto container = parse_container(file, known);
  if (!container) return std::unexpected(container.error());
  const Chunk* skel = container->find(kSkel);
  const Chunk* segm = container->find(kSegm);
  if (!skel || !segm) return fail(Errc::missing_chunk, "SKEL and SEGM are required");

  ClipV0 c;
  ByteReader s(skel->payload);
  if (s.get<std::uint16_t>() != kSkelLayout) return fail(Errc::unsupported_version, "unknown SKEL layout");
  const std::uint16_t bones = s.get<std::uint16_t>();
  if (!s.has(std::uint64_t{bones} * 16)) return fail(Errc::out_of_range, "bone count exceeds SKEL payload");
  for (std::uint16_t b = 0; b < bones && s.ok(); ++b) {
    c.bone_names.push_back(s.get_string(s.get<std::uint16_t>()));
    c.parents.push_back(s.get<std::int16_t>());
    c.offsets.push_back(get_vec3(s));
  }
  if (!s.ok()) return fail(Errc::out_of_range, "SKEL payload too short");
  if (bones == 0 || !valid_forest(c.parents)) return fail(Errc::invalid_argument, "SKEL parents do not form a tree");

  ByteReader g(segm->payload);
  if (g.get<std::uint16_t>() != kSegmCodec) return fail(Errc::unsupported_version, "SEGM codec version is not 0");
  const std::uint32_t frames = g.get<std::uint32_t>();
  c.rate_hz = g.get<double>();
  c.start_s = g.get<double>();
  const std::uint64_t frame_bytes = (3 + std::uint64_t{bones} * 5) * sizeof(float);
  if (!g.has(std::uint64_t{frames} * frame_bytes)) return fail(Errc::out_of_range, "frame count exceeds SEGM payload");
  if (segm->payload.size() != 2 + 4 + 8 + 8 + std::uint64_t{frames} * frame_bytes)
    return fail(Errc::invalid_argument, "SEGM size does not match the SKEL bone count");
  c.root.reserve(frames);
  c.rotations.reserve(std::uint64_t{frames} * bones);
  c.confidence.reserve(std::uint64_t{frames} * bones);
  for (std::uint32_t f = 0; f < frames; ++f) {
    c.root.push_back(get_vec3(g));
    for (std::uint16_t b = 0; b < bones; ++b) {
      Quat q;
      q.w = g.get<float>();
      q.x = g.get<float>();
      q.y = g.get<float>();
      q.z = g.get<float>();
      c.rotations.push_back(q);
      c.confidence.push_back(g.get<float>());
    }
  }
  if (!g.ok()) return fail(Errc::out_of_range, "SEGM payload too short");
  if (auto ok = validate_values(c); !ok) return std::unexpected(ok.error());

  c.contacts.assign(frames, 0);
  if (const Chunk* cntc = container->find(kCntc)) {
    ByteReader k(cntc->payload);
    if (k.get<std::uint32_t>() != frames || !k.has(frames))
      return fail(Errc::invalid_argument, "CNTC frame count differs from SEGM");
    for (auto& v : c.contacts) v = k.get<std::uint8_t>();
  }
  if (const Chunk* meta = container->find(kMeta))
    c.meta.assign(reinterpret_cast<const char*>(meta->payload.data()), meta->payload.size());
  return c;
}

}  // namespace chaos
