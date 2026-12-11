#include "pose2d/detections_io.h"

#include "codec/bytes.h"
#include "codec/container.h"

#include <array>

namespace chaos {
namespace {

constexpr FourCC kDets = fourcc("DETS");
constexpr std::uint16_t kVersion = 1;  // 1: + has_3d, 70 3D keypoints per person, shot cuts
constexpr size_t kHashLen = 16;
constexpr size_t kPersonBytes = (4 + 1 + kHalpeCount * 3 + kMhrKeypoints * 3) * sizeof(float) + 1;

std::unexpected<Error> fail(Errc code, std::string message) {
  return std::unexpected(make_error(code, "detection cache: " + std::move(message)));
}

}  // namespace

std::vector<std::byte> encode_detections(const DetectionCache& cache) {
  ByteWriter w;
  w.put(kVersion);
  w.put(static_cast<std::uint16_t>(kHalpeCount));
  std::string hash = cache.source_hash;
  hash.resize(kHashLen, '0');
  w.put_bytes(hash);
  w.put(static_cast<std::uint32_t>(cache.frames.size()));
  for (size_t f = 0; f < cache.frames.size(); ++f) {
    w.put(f < cache.times.size() ? cache.times[f] : 0.0);
    w.put(static_cast<std::uint16_t>(cache.frames[f].size()));
    for (const Pose2D& p : cache.frames[f]) {
      for (float b : p.box) w.put(b);
      w.put(p.box_score);
      for (const Keypoint& k : p.kp) {
        w.put(k.x);
        w.put(k.y);
        w.put(k.score);
      }
      w.put(static_cast<std::uint8_t>(p.has_3d));
      for (const Vec3& k : p.kp3d) {
        w.put(k.x);
        w.put(k.y);
        w.put(k.z);
      }
    }
  }
  w.put(static_cast<std::uint32_t>(cache.cuts.size()));
  for (int c : cache.cuts) w.put(static_cast<std::uint32_t>(c));
  std::vector<std::byte> payload = w.take();
  std::array<ChunkIn, 1> chunks{{{kDets, kChunkCritical, payload}}};
  return write_container(chunks);
}

Result<DetectionCache> decode_detections(std::span<const std::byte> file) {
  std::array<FourCC, 1> known{kDets};
  auto container = parse_container(file, known);
  if (!container) return std::unexpected(container.error());
  const Chunk* chunk = container->find(kDets);
  if (!chunk) return fail(Errc::missing_chunk, "no DETS chunk");

  ByteReader r(chunk->payload);
  if (r.get<std::uint16_t>() != kVersion) return fail(Errc::unsupported_version, "unknown DETS version");
  if (r.get<std::uint16_t>() != kHalpeCount) return fail(Errc::invalid_argument, "joint count is not 26");
  DetectionCache cache;
  cache.source_hash = r.get_string(kHashLen);
  const std::uint32_t frames = r.get<std::uint32_t>();
  if (!r.has(std::uint64_t{frames} * (sizeof(double) + sizeof(std::uint16_t))))
    return fail(Errc::out_of_range, "frame count exceeds payload");
  cache.times.reserve(frames);
  cache.frames.resize(frames);
  for (std::uint32_t f = 0; f < frames; ++f) {
    cache.times.push_back(r.get<double>());
    const std::uint16_t count = r.get<std::uint16_t>();
    if (!r.has(std::uint64_t{count} * kPersonBytes)) return fail(Errc::out_of_range, "person count exceeds payload");
    cache.frames[f].resize(count);
    for (Pose2D& p : cache.frames[f]) {
      for (float& b : p.box) b = r.get<float>();
      p.box_score = r.get<float>();
      for (Keypoint& k : p.kp) k = {r.get<float>(), r.get<float>(), r.get<float>()};
      p.has_3d = r.get<std::uint8_t>() != 0;
      for (Vec3& k : p.kp3d) k = {r.get<float>(), r.get<float>(), r.get<float>()};
    }
  }
  const std::uint32_t cuts = r.get<std::uint32_t>();
  if (!r.has(std::uint64_t{cuts} * sizeof(std::uint32_t))) return fail(Errc::out_of_range, "cut count exceeds payload");
  for (std::uint32_t i = 0; i < cuts; ++i) {
    const std::uint32_t c = r.get<std::uint32_t>();
    if (c == 0 || c >= frames || (!cache.cuts.empty() && static_cast<int>(c) <= cache.cuts.back()))
      return fail(Errc::out_of_range, "cut index outside the clip or not ascending");
    cache.cuts.push_back(static_cast<int>(c));
  }
  if (!r.ok()) return fail(Errc::out_of_range, "payload too short");
  return cache;
}

}  // namespace chaos
