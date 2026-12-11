#include "solve/kinematics.h"

#include <algorithm>
#include <cmath>

namespace chaos {

std::array<Quat, kBoneCount> world_rotations(std::span<const Quat, kBoneCount> local) {
  std::array<Quat, kBoneCount> world{};
  for (int i = 0; i < kBoneCount; ++i) {
    const int p = kBoneParents[i];
    world[i] = p < 0 ? local[i] : normalize(world[p] * local[i]);
  }
  return world;
}

std::array<Vec3, kBoneCount> forward_kinematics(const Skeleton& skel, Vec3 root, std::span<const Quat, kBoneCount> local) {
  const auto world = world_rotations(local);
  std::array<Vec3, kBoneCount> pos{};
  for (int i = 0; i < kBoneCount; ++i) {
    const int p = kBoneParents[i];
    pos[i] = p < 0 ? root : pos[p] + rotate(world[p], skel.offsets[i]);
  }
  return pos;
}

TwoBoneResult two_bone_ik(Vec3 a, Vec3 b, Vec3 c, Quat a_world, Quat b_world, Vec3 target, Vec3 pole) {
  const float l1 = length(b - a), l2 = length(c - b);
  const Vec3 to_target = target - a;
  const float d = std::clamp(length(to_target), std::fabs(l1 - l2) + 1e-6f, (l1 + l2) * 0.9999f);
  const Vec3 t = normalize(to_target);

  // Knee direction: the part of (pole − a) perpendicular to t; fall back to the current knee.
  Vec3 perp = (pole - a) - t * dot(pole - a, t);
  if (length(perp) < 1e-6f) perp = (b - a) - t * dot(b - a, t);
  perp = normalize(perp);

  const float cos_a = std::clamp((l1 * l1 + d * d - l2 * l2) / (2 * l1 * d), -1.0f, 1.0f);
  const float sin_a = std::sqrt(std::max(0.0f, 1 - cos_a * cos_a));
  const Vec3 knee = a + t * (l1 * cos_a) + perp * (l1 * sin_a);
  const Vec3 ankle = a + t * d;

  const Quat delta_a = from_to(b - a, knee - a);
  const Quat delta_b = from_to(rotate(delta_a, c - b), ankle - knee);
  return {normalize(delta_a * a_world), normalize(delta_b * delta_a * b_world)};
}

}  // namespace chaos
