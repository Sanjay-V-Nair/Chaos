#pragma once

// Object-space virtual-vertex error (spec §10.3): each bone carries three vertices at shell distance along its
// local axes; a bone's error is the largest distance between their raw and lossy object-space positions.

#include "codec/clip.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace chaos {

struct Xform {
  Quat r;
  Vec3 t;
};

// Object-space transforms for one frame. Bone 0's translation is root; any other root bone's is its offset.
std::vector<Xform> object_space(std::span<const std::int16_t> parents, std::span<const Vec3> offsets, Vec3 root,
                                std::span<const Quat> local);

// Worst error per bone over frames [first, first + count). root_lossy has one entry per clip frame, rot_lossy
// one per frame × bone, laid out like raw.rotations. out has one entry per bone.
void bone_errors(const Clip& raw, std::span<const Vec3> root_lossy, std::span<const Quat> rot_lossy, std::size_t first,
                 std::size_t count, float shell_m, std::span<float> out);

// shell_m plus the longest chain of bind offsets from each bone down to any descendant.
std::vector<float> bone_reach(std::span<const std::int16_t> parents, std::span<const Vec3> offsets, float shell_m);

}  // namespace chaos
