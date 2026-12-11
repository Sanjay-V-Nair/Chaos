#pragma once

// .chaos v0 clip: skeleton + per-frame root and local rotations + foot contacts. Development only (spec §10.3):
// phase 3 replaces it and readers will not support it. Layout: docs/format/chaos-container.md, "v0 payloads".

#include "core/error.h"
#include "core/math.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace chaos {

struct ClipV0 {
  std::vector<std::string> bone_names;
  std::vector<std::int16_t> parents;  // -1 = root, else an earlier bone (parents before children)
  std::vector<Vec3> offsets;          // bind offset from parent, metres
  double rate_hz = 30;
  double start_s = 0;
  std::vector<Vec3> root;             // per frame: first root bone's world translation
  std::vector<Quat> rotations;        // [frame][bone], local, unit
  std::vector<float> confidence;      // [frame][bone]
  std::vector<std::uint8_t> contacts; // per frame: bit 0 left foot planted, bit 1 right
  std::string meta;                   // "key=value\n" lines

  std::size_t frames() const { return root.size(); }
  bool operator==(const ClipV0&) const = default;
};

Result<std::vector<std::byte>> encode_clip_v0(const ClipV0& clip);
Result<ClipV0> decode_clip_v0(std::span<const std::byte> file);

}  // namespace chaos
