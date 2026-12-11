#pragma once

// Minimal BVH reader for the codec bench (CMU reference clips). Each ROOT/JOINT becomes a bone in file order;
// End Sites are dropped. Rotation channels compose in file order (e.g. Z X Y → Rz·Rx·Ry, degrees). The first
// root's position channels plus its OFFSET give Clip::root; position channels on other joints are ignored.
// Lengths are multiplied by unit_to_m. Confidence is 1 and contacts are 0.

#include "codec/clip.h"

#include <filesystem>
#include <string_view>

namespace chaos {

Result<Clip> parse_bvh(std::string_view text, float unit_to_m);
Result<Clip> load_bvh(const std::filesystem::path& path, float unit_to_m);

}  // namespace chaos
