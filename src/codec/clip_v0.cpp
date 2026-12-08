#include "codec/clip_v0.h"

#include "codec/bytes.h"
#include "codec/container.h"

#include <array>

namespace chaos {
namespace {

constexpr FourCC kSkel = fourcc("SKEL");
constexpr FourCC kSegm = fourcc("SEGM");
constexpr FourCC kMeta = fourcc("META");
constexpr std::uint16_t kVersion = 0;

std::unexpected<Error> fail(Errc code, std::string message) {
  return std::unexpected(make_error(code, ".chaos v0: " + std::move(message)));
}

// Every parent is -1 or another joint, and following parents always reaches a root.
bool valid_forest(std::span<const std::int16_t> parents) {
  const auto n = static_cast<std::int64_t>(parents.size());
  for (std::int64_t j = 0; j < n; ++j) {
    std::int64_t p = j;
    for (std::int64_t steps = 0; p != -1; ++steps) {
      if (steps > n) return false;  // cycle
      p = parents[p];
      if (p < -1 || p >= n) return false;
    }
  }
  return true;
}

}  // namespace

Result<std::vector<std::byte>> encode_clip_v0(const ClipV0& c) {
  const size_t joints = c.joint_names.size(), frames = c.times.size();
  if (joints == 0 || joints > 0xFFFF || c.parents.size() != joints)
    return fail(Errc::invalid_argument, "joint names and parents must match, 1–65535 joints");
  if (frames > 0xFFFFFFFFu || c.positions.size() != frames * joints * 3 || c.confidence.size() != frames * joints)
    return fail(Errc::invalid_argument, "positions/confidence do not match frames × joints");
  if (!valid_forest(c.parents)) return fail(Errc::invalid_argument, "parents do not form a tree");
  for (const auto& name : c.joint_names)
    if (name.size() > 255) return fail(Errc::invalid_argument, "joint name longer than 255 bytes");

  ByteWriter skel;
  skel.put(kVersion);
  skel.put(static_cast<std::uint16_t>(joints));
  for (size_t j = 0; j < joints; ++j) {
    skel.put(c.parents[j]);
    skel.put(static_cast<std::uint8_t>(c.joint_names[j].size()));
    skel.put_bytes(c.joint_names[j]);
  }
  ByteWriter segm;
  segm.put(kVersion);
  segm.put(static_cast<std::uint16_t>(joints));
  segm.put(static_cast<std::uint32_t>(frames));
  for (double t : c.times) segm.put(t);
  for (float v : c.positions) segm.put(v);
  for (float v : c.confidence) segm.put(v);

  const std::vector<std::byte> s = skel.take(), g = segm.take();
  std::span<const std::byte> meta(reinterpret_cast<const std::byte*>(c.meta.data()), c.meta.size());
  std::array<ChunkIn, 3> chunks{{{kSkel, kChunkCritical, s}, {kSegm, kChunkCritical, g}, {kMeta, 0, meta}}};
  return write_container(chunks);
}

Result<ClipV0> decode_clip_v0(std::span<const std::byte> file) {
  std::array<FourCC, 3> known{kSkel, kSegm, kMeta};
  auto container = parse_container(file, known);
  if (!container) return std::unexpected(container.error());
  const Chunk* skel = container->find(kSkel);
  const Chunk* segm = container->find(kSegm);
  if (!skel || !segm) return fail(Errc::missing_chunk, "SKEL and SEGM are required");

  ClipV0 c;
  ByteReader s(skel->payload);
  if (s.get<std::uint16_t>() != kVersion) return fail(Errc::unsupported_version, "unknown SKEL version");
  const std::uint16_t joints = s.get<std::uint16_t>();
  if (!s.has(std::uint64_t{joints} * 3)) return fail(Errc::out_of_range, "joint count exceeds SKEL payload");
  for (std::uint16_t j = 0; j < joints; ++j) {
    c.parents.push_back(s.get<std::int16_t>());
    c.joint_names.push_back(s.get_string(s.get<std::uint8_t>()));
  }
  if (!s.ok()) return fail(Errc::out_of_range, "SKEL payload too short");
  if (joints == 0 || !valid_forest(c.parents)) return fail(Errc::invalid_argument, "SKEL parents do not form a tree");

  ByteReader g(segm->payload);
  if (g.get<std::uint16_t>() != kVersion) return fail(Errc::unsupported_version, "SEGM codec version is not 0");
  if (g.get<std::uint16_t>() != joints) return fail(Errc::invalid_argument, "SEGM and SKEL joint counts differ");
  const std::uint32_t frames = g.get<std::uint32_t>();
  const std::uint64_t samples = std::uint64_t{frames} * joints;
  if (!g.has(std::uint64_t{frames} * sizeof(double) + samples * 4 * sizeof(float)))
    return fail(Errc::out_of_range, "frame count exceeds SEGM payload");
  c.times.resize(frames);
  c.positions.resize(samples * 3);
  c.confidence.resize(samples);
  for (double& t : c.times) t = g.get<double>();
  for (float& v : c.positions) v = g.get<float>();
  for (float& v : c.confidence) v = g.get<float>();
  if (!g.ok()) return fail(Errc::out_of_range, "SEGM payload too short");

  if (const Chunk* meta = container->find(kMeta))
    c.meta.assign(reinterpret_cast<const char*>(meta->payload.data()), meta->payload.size());
  return c;
}

}  // namespace chaos
