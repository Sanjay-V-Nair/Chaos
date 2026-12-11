#pragma once

// .chaos codec v1 (spec §10.3): track classes in TRAK, 16-frame range-reduced segments with a bit rate per track
// per segment in SEGM, confidence in CONF. Byte layout: docs/format/chaos-container.md, "v1 payloads".

#include "codec/clip.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace chaos {

inline constexpr std::uint16_t kSegmCodecV1 = 1;

struct CodecSettings {
  float max_error_m = 0.0001f;  // 0.01 cm object-space virtual-vertex error
  float shell_m = 0.03f;        // virtual-vertex distance from each bone
  bool force_max_bits = false;  // every animated track at 23 bits (size baseline)
};

// invalid_argument for a clip validate_clip rejects or one past the limits (1..1024 bones, frames × bones ≤ 2^24).
Result<std::vector<std::byte>> encode_clip(const Clip& clip, const CodecSettings& settings = {});
// Decodes every released codec version (v1). Codec v0 files are unsupported_version: re-bake them.
Result<Clip> decode_clip(std::span<const std::byte> file);

}  // namespace chaos
