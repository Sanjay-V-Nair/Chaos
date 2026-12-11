#pragma once

// .chaos v0 clip: skeleton + per-frame root and local rotations + foot contacts. Development only (spec §10.3):
// phase 3 replaces it and readers will not support it. Layout: docs/format/chaos-container.md, "v0 payloads".

#include "codec/clip.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace chaos {


Result<std::vector<std::byte>> encode_clip_v0(const Clip& clip);
Result<Clip> decode_clip_v0(std::span<const std::byte> file);

}  // namespace chaos
