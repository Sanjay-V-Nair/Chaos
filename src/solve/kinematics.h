#pragma once

#include "core/math.h"
#include "solve/skeleton.h"

#include <array>
#include <span>

namespace chaos {

// World rotation of every bone from local rotations (Hips local = world).
std::array<Quat, kBoneCount> world_rotations(std::span<const Quat, kBoneCount> local);

// World joint positions: root translation + local rotations, parents before children.
std::array<Vec3, kBoneCount> forward_kinematics(const Skeleton& skel, Vec3 root, std::span<const Quat, kBoneCount> local);

struct TwoBoneResult {
  Quat a_world, b_world;
};
// Rotates a (hip) and b (knee) in world space so c (ankle) reaches target; the bend stays on the pole side.
// Unreachable targets straighten the chain toward them.
TwoBoneResult two_bone_ik(Vec3 a, Vec3 b, Vec3 c, Quat a_world, Quat b_world, Vec3 target, Vec3 pole);

}  // namespace chaos
