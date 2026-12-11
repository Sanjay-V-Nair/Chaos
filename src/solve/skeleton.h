#pragma once

// Canonical body skeleton (spec §7.3, body bones only): names, hierarchy, anthropometric bind pose.

#include "core/math.h"

#include <array>
#include <cstdint>
#include <string_view>

namespace chaos {

inline constexpr int kBoneCount = 22;

enum Bone : int {
  Hips, Spine, Chest, UpperChest, Neck, Head,
  LeftShoulder, LeftUpperArm, LeftLowerArm, LeftHand,
  RightShoulder, RightUpperArm, RightLowerArm, RightHand,
  LeftUpperLeg, LeftLowerLeg, LeftFoot, LeftToes,
  RightUpperLeg, RightLowerLeg, RightFoot, RightToes,
};

extern const std::array<std::string_view, kBoneCount> kBoneNames;  // Unity Humanoid names
extern const std::array<std::int16_t, kBoneCount> kBoneParents;    // Hips = -1; parents come first

// Halpe-26 joint marking each bone's head, or -1 for Spine/Chest/UpperChest (placed on the hips→neck line).
extern const std::array<std::int16_t, kBoneCount> kBoneFromHalpe;

// Extra lengths beyond the last joints, as fractions of height (drawing and scale only).
inline constexpr float kHeadTopFraction = 0.130f;
inline constexpr float kHandFraction = 0.108f;
inline constexpr float kToeTipFraction = 0.050f;
inline constexpr float kAnkleHeightFraction = 0.039f;

struct Skeleton {
  std::array<Vec3, kBoneCount> offsets;  // bind translation in parent space, metres; Hips = root bind position
};

// T-pose facing +Z, left = +X, identity bind rotations, Winter's segment table scaled to height_m.
Skeleton anthropometric_skeleton(float height_m);

}  // namespace chaos
