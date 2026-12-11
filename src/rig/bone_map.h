#pragma once

// Rig bone → canonical bone mapping (spec §9.2): name aliases (Mixamo, 3ds Max Biped, Unity, Unreal), position in
// the chain below Hips, side, and bind direction, solved as one assignment with the Hungarian algorithm. Rig bones
// are assumed to face +Z with left at +X (the FBX and Mixamo convention).

#include "rig/rig.h"
#include "solve/skeleton.h"

#include <array>
#include <string>
#include <string_view>

namespace chaos {

struct BoneMap {
  std::array<std::int16_t, kBoneCount> rig_bone;  // canonical bone → rig bone, −1 unmapped
  std::array<float, kBoneCount> cost;             // assignment cost per canonical bone
  bool ambiguous = false;  // some bone was placed without a name match, or a core bone is unmapped: ask the user
};

// Lower case; drops everything up to the last ':' or '|', a leading "bip01"/"bip001", and '_', '.', '-', ' '.
std::string normalized_bone_name(std::string_view name);

BoneMap map_bones(const Rig& rig);

}  // namespace chaos
