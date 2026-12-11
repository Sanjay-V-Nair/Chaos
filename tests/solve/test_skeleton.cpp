#include "solve/kinematics.h"
#include "solve/skeleton.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

using namespace chaos;
using Catch::Approx;

namespace {

constexpr float kH = 1.75f;

std::array<Quat, kBoneCount> identity() { return {}; }

struct Leg {
  Vec3 knee, ankle;
};

// Applies the IK result the way FK would: hip at a, knee and ankle follow the new world rotations.
Leg apply(Vec3 a, Vec3 b, Vec3 c, Quat a0, Quat b0, const TwoBoneResult& r) {
  const Vec3 knee = a + rotate(r.a_world * conjugate(a0), b - a);
  const Vec3 ankle = knee + rotate(r.b_world * conjugate(b0), c - b);
  return {knee, ankle};
}

}  // namespace

TEST_CASE("canonical skeleton has 22 bones in parent-first order") {
  CHECK(kBoneParents[Hips] == -1);
  for (int i = 1; i < kBoneCount; ++i) {
    CHECK(kBoneParents[i] >= 0);
    CHECK(kBoneParents[i] < i);
  }
  CHECK(kBoneNames[LeftUpperLeg] == "LeftUpperLeg");
}

TEST_CASE("bind pose stands height tall with feet on the floor") {
  const Skeleton s = anthropometric_skeleton(kH);
  const auto id = identity();
  const auto p = forward_kinematics(s, s.offsets[Hips], id);
  CHECK(p[LeftToes].y == Approx(0).margin(1e-4));
  CHECK(p[RightToes].y == Approx(0).margin(1e-4));
  CHECK(p[LeftFoot].y == Approx(0.039f * kH).margin(1e-4));
  CHECK(p[Head].y + 0.130f * kH == Approx(kH).margin(1e-4));
  CHECK(p[LeftUpperArm].x > 0);  // left is +X
}

TEST_CASE("forward kinematics applies a knee bend") {
  const Skeleton s = anthropometric_skeleton(kH);
  auto local = identity();
  local[LeftLowerLeg] = axis_angle({1, 0, 0}, std::numbers::pi_v<float> / 2);
  const auto p = forward_kinematics(s, s.offsets[Hips], local);
  CHECK(std::fabs(p[LeftFoot].z - p[LeftLowerLeg].z) == Approx(0.246f * kH).margin(1e-4));
  CHECK(p[LeftFoot].y == Approx(p[LeftLowerLeg].y).margin(1e-4));
}

TEST_CASE("two_bone_ik reaches a reachable target and keeps the knee on the pole side") {
  const Vec3 a{0, 1, 0}, b{0, 0.5f, 0}, c{0, 0, 0};
  const Vec3 target{0, 0.2f, 0.3f}, pole{0, 0.5f, 1};
  const auto r = two_bone_ik(a, b, c, Quat{}, Quat{}, target, pole);
  const Leg leg = apply(a, b, c, Quat{}, Quat{}, r);
  CHECK(length(leg.ankle - target) < 1e-4f);
  CHECK(length(leg.knee - a) == Approx(0.5f).margin(1e-4));
  CHECK(leg.knee.z > 0.1f);  // bent toward the pole
}

TEST_CASE("two_bone_ik straightens toward an unreachable target without NaN") {
  const Vec3 a{0, 1, 0}, b{0, 0.5f, 0.1f}, c{0, 0, 0};
  const auto r = two_bone_ik(a, b, c, Quat{}, Quat{}, {0, -5, 0}, {0, 0.5f, 1});
  const Leg leg = apply(a, b, c, Quat{}, Quat{}, r);
  CHECK(std::isfinite(leg.ankle.y));
  CHECK(leg.ankle.y < 1 - length(b - a) - length(c - b) + 1e-3f);
  CHECK(std::fabs(leg.ankle.x) < 1e-3f);
}
