// Fuzzes the codec v1 payload decoders. Chunk hashes stop random bytes at the container, so this target takes the
// golden clip's chunks, replaces one payload with the fuzzer's bytes (first byte picks which) and re-wraps them with
// valid hashes before decode_clip.
#include "codec/clip_codec.h"
#include "codec/container.h"

#include <array>
#include <vector>

namespace {
constexpr std::array<chaos::FourCC, 7> kKnown{chaos::fourcc("SKEL"), chaos::fourcc("TRAK"), chaos::fourcc("SEGM"),
                                              chaos::fourcc("CONF"), chaos::fourcc("CNTC"), chaos::fourcc("META"),
                                              chaos::fourcc("RIGS")};

// A small valid clip with a RIGS chunk: 3 bones, 20 frames, one bone and the root animated.
const std::vector<std::byte>& base() {
  static const std::vector<std::byte> bytes = [] {
    chaos::Clip c;
    c.bone_names = {"a", "b", "c"};
    c.parents = {-1, 0, 1};
    c.offsets = {{0, 1, 0}, {0, 0.3f, 0}, {0, 0.3f, 0}};
    for (int f = 0; f < 20; ++f) {
      c.root.push_back({0.01f * static_cast<float>(f), 1, 0});
      c.rotations.insert(c.rotations.end(), {chaos::Quat{}, chaos::axis_angle({1, 0, 0}, 0.05f * static_cast<float>(f)), chaos::Quat{}});
      c.confidence.insert(c.confidence.end(), {1, 0.5f, 0});
      c.contacts.push_back(static_cast<std::uint8_t>(f & 3));
    }
    chaos::RigMotion rig{c, std::vector<std::int16_t>(22, -1)};
    rig.map[0] = 0;
    rig.map[1] = 2;
    return chaos::encode_clip(c, {}, &rig).value();
  }();
  return bytes;
}
}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const unsigned char* data, size_t size) {
  if (size == 0) return 0;
  const auto parsed = chaos::parse_container(base(), kKnown).value();
  const std::size_t pick = data[0] % parsed.chunks.size();
  const std::span<const std::byte> fuzz(reinterpret_cast<const std::byte*>(data + 1), size - 1);
  std::vector<chaos::ChunkIn> in;
  for (std::size_t i = 0; i < parsed.chunks.size(); ++i)
    in.push_back({parsed.chunks[i].type, parsed.chunks[i].flags, i == pick ? fuzz : parsed.chunks[i].payload});
  const auto file = chaos::write_container(in);
  (void)chaos::decode_clip(file);  // neither may crash, whatever the payload
  (void)chaos::decode_rig(file);
  return 0;
}
