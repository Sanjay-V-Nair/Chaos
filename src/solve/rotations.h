#pragma once

// Bone lengths and local rotations from lifted 3D joints (spec §8.3 steps 4–5).

#include "core/error.h"
#include "core/math.h"
#include "solve/skeleton.h"
#include "solve/learned_lift.h"

#include <array>
#include <vector>

namespace chaos {

struct BodyAnim {
  double rate_hz = 30, start_s = 0;
  Skeleton skel;                                     // median lengths, rescaled to height
  std::vector<Vec3> root;                            // Hips world translation per frame
  std::vector<std::array<Quat, kBoneCount>> local;   // Hips local = world rotation
  std::vector<std::array<float, kBoneCount>> confidence;
  std::vector<int> cuts;  // ascending frame indices where a new camera shot starts
};

struct JointLimit {
  float swing_deg, twist_deg;
};
extern const std::array<JointLimit, kBoneCount> kJointLimits;

// Lengths: per bone the median over confident frames, then scaled so the bind pose stands height_m tall.
// Rotations: world = look_rotation(aim, side) against the bind pose, local = parent⁻¹ · world, swing-twist
// clamped to kJointLimits. Where side is undefined (straight limb, unseen ears/nose/toes), the previous frame's
// side carries over, so twist does not jump. At a cut the carry restarts from the bind pose.
Result<BodyAnim> solve_rotations(const Lifted3D& lifted, float height_m);

// Swing-twist clamps every bone of every frame to kJointLimits, about its bind direction. Hands and toes are free.
void clamp_to_limits(BodyAnim& anim);

}  // namespace chaos
