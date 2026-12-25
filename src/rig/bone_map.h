#pragma once

// Rig bone → canonical bone mapping (spec §9.2): name aliases (Mixamo, 3ds Max Biped, Unity, Unreal), position in
// the chain below Hips, side, and bind direction, solved as one assignment with the Hungarian algorithm. Rig bones
// are assumed to face +Z with left at +X (the FBX and Mixamo convention).

#include "rig/rig.h"
#include "solve/skeleton.h"

#include <array>
#include <span>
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

// The user's correction for one canonical bone: a rig bone name, or "" for unmapped.
struct BoneFix {
  int bone = 0;
  std::string rig_name;
  bool operator==(const BoneFix&) const = default;
};

// Applies fixes in order. A fixed rig bone is taken from any other canonical bone mapped to it. Any fix means the
// user has reviewed the mapping, so it is no longer ambiguous. invalid_argument for a name the rig does not have.
Result<BoneMap> apply_fixes(BoneMap map, const Rig& rig, std::span<const BoneFix> fixes);

}  // namespace chaos
