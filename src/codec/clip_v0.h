#pragma once

// .chaos v0 clip: joint positions per frame. Development only (spec §10.3): phase 3 replaces it
// and readers will not support it. Layout: docs/format/chaos-container.md, "v0 payloads".

#include "core/error.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace chaos {

struct ClipV0 {
  std::vector<std::string> joint_names;
  std::vector<std::int16_t> parents;  // -1 = root; must form a forest (no cycles)
  std::vector<double> times;          // seconds
  std::vector<float> positions;       // frame-major: [frame][joint][xyz], metres
  std::vector<float> confidence;      // [frame][joint]
  std::string meta;                   // "key=value\n" lines

  bool operator==(const ClipV0&) const = default;
};

Result<std::vector<std::byte>> encode_clip_v0(const ClipV0& clip);
Result<ClipV0> decode_clip_v0(std::span<const std::byte> file);

}  // namespace chaos
