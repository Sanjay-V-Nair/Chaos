#include "solve/kinematics.h"
#include "solve/rotations.h"
#include "synthetic_motion.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

using namespace chaos;
using namespace chaos::test;

namespace {

constexpr float kH = 1.75f;
constexpr float kDeg = std::numbers::pi_v<float> / 180;

// Ground truth as if the lift were perfect.
Lifted3D truth(const Synthetic& s) {
  Lifted3D l;
  l.joints = s.joints;
  l.halpe = s.halpe;
  l.confidence.assign(s.joints.size(), {});
  l.halpe_score.assign(s.joints.size(), {});
  for (auto& c : l.confidence) c.fill(0.9f);
  for (auto& c : l.halpe_score) c.fill(0.9f);
  return l;
}

float twist_deg(Quat q, Vec3 axis) { return angle_between(Quat{}, swing_twist(q, axis).twist) / kDeg; }

}  // namespace

TEST_CASE("bind-pose input gives identity local rotations") {
  const auto a = solve_rotations(truth(make_motion(Motion::stand, 0.2, kH, 0, 1)), kH);
  REQUIRE(a);
  for (const auto& frame : a->local)
    for (int b = 0; b < kBoneCount; ++b) CHECK(angle_between(frame[b], Quat{}) < 1e-3f);
}

TEST_CASE("synthetic arm raise is recovered within 5 degrees") {
  const auto s = make_motion(Motion::arm_raise, 1.5, kH, 0, 1);
  const auto a = solve_rotations(truth(s), kH).value();
  for (size_t f = 0; f < s.local.size(); ++f)
    for (Bone b : {LeftUpperArm, RightUpperArm, LeftLowerArm, RightLowerArm})
      CHECK(angle_between(a.local[f][b], s.local[f][b]) < 5 * kDeg);
}

TEST_CASE("a straight leg carries the previous twist") {
  const auto s = make_motion(Motion::walk_in_place, 2, kH, 0, 1);
  const auto a = solve_rotations(truth(s), kH).value();
  for (size_t f = 1; f < a.local.size(); ++f)
    for (Bone b : {LeftUpperLeg, RightUpperLeg})
      CHECK(std::fabs(twist_deg(a.local[f][b], {0, -1, 0}) - twist_deg(a.local[f - 1][b], {0, -1, 0})) < 1.0f);
}

TEST_CASE("an over-bent knee is clamped to 150 degrees") {
  auto l = truth(make_motion(Motion::stand, 0.1, kH, 0, 1));
  const Skeleton skel = anthropometric_skeleton(kH);
  for (auto& j : l.joints) {
    j[LeftFoot] = j[LeftLowerLeg] + rotate(axis_angle({1, 0, 0}, 170 * kDeg), skel.offsets[LeftFoot]);
    j[LeftToes] = j[LeftFoot] + rotate(axis_angle({1, 0, 0}, 170 * kDeg), skel.offsets[LeftToes]);
  }
  const auto a = solve_rotations(l, kH).value();
  for (const auto& frame : a.local) CHECK(angle_between(frame[LeftLowerLeg], Quat{}) <= 150 * kDeg + 1e-3f);
}

TEST_CASE("FK of the solved rotations reproduces the lifted joints within 1 cm") {
  const auto s = make_motion(Motion::walk_in_place, 2, kH, 0, 1);
  const auto a = solve_rotations(truth(s), kH).value();
  for (size_t f = 0; f < s.joints.size(); ++f) {
    const auto p = forward_kinematics(a.skel, a.root[f], a.local[f]);
    for (int b = 0; b < kBoneCount; ++b) CHECK(length(p[b] - s.joints[f][b]) < 0.01f);
  }
}

TEST_CASE("final: overlapping toes and ears do not flip foot or head twist") {
  auto l = truth(make_motion(Motion::stand, 1, kH, 0, 1));
  for (size_t f = 0; f < l.halpe.size(); ++f) {
    const float s = f % 2 ? 1.0f : -1.0f;  // profile view: small toe and ears collapse onto noise
    l.halpe[f][22] = l.halpe[f][20] + Vec3{0.001f * s, 0, 0};
    l.halpe[f][23] = l.halpe[f][21] + Vec3{0.001f * s, 0, 0};
    l.halpe[f][3] = l.halpe[f][4] + Vec3{0.001f * s, 0, 0};
  }
  const auto a = solve_rotations(l, kH).value();
  for (size_t f = 1; f < a.local.size(); ++f)
    for (Bone b : {LeftFoot, RightFoot, Head}) CHECK(angle_between(a.local[f][b], a.local[f - 1][b]) < 5 * kDeg);
}

TEST_CASE("final: a hanging bent arm on the first frame keeps its elbow forward") {
  const Skeleton skel = anthropometric_skeleton(kH);
  std::array<Quat, kBoneCount> q{};
  q[LeftUpperArm] = axis_angle({0, 0, 1}, -90 * kDeg);   // +X arm hangs down
  q[LeftLowerArm] = axis_angle({0, 1, 0}, -60 * kDeg);   // forearm bends forward (+Z)
  auto l = truth(make_motion(Motion::stand, 1.0 / 30, kH, 0, 1));
  auto j = forward_kinematics(skel, skel.offsets[Hips], q);
  j[LeftLowerArm] = j[LeftLowerArm] + Vec3{-0.01f, 0, 0};  // elbow tucked 1 cm toward the body
  l.joints[0] = j;
  const auto a = solve_rotations(l, kH).value();
  const auto p = forward_kinematics(a.skel, a.root[0], a.local[0]);
  CHECK(length(p[LeftHand] - j[LeftHand]) < 0.03f);
  CHECK(p[LeftHand].z > j[LeftLowerArm].z);
}

TEST_CASE("final: a one-frame left/right label swap does not turn the hips") {
  auto l = truth(make_motion(Motion::stand, 1, kH, 0, 1));
  std::swap(l.joints[10][LeftUpperLeg], l.joints[10][RightUpperLeg]);
  std::swap(l.joints[10][LeftUpperArm], l.joints[10][RightUpperArm]);
  const auto a = solve_rotations(l, kH).value();
  for (size_t f = 1; f < a.local.size(); ++f) CHECK(angle_between(a.local[f][Hips], a.local[f - 1][Hips]) < 30 * kDeg);
}

TEST_CASE("a straight arm takes its twist from the elbow landmarks") {
  // T-pose, arms straight: the bend plane says nothing, the elbow's front (cubital fossa − olecranon) turns 40°.
  auto l = truth(make_motion(Motion::stand, 21.0 / 30, kH, 0, 1));
  for (size_t f = 0; f < l.joints.size(); ++f) {
    const Quat q = axis_angle({1, 0, 0}, 2.0f * static_cast<float>(f) * kDeg);
    l.elbow_front.push_back({rotate(q, Vec3{0, 0, 1}), Vec3{0, 0, 1}});
  }
  const auto a = solve_rotations(l, kH).value();
  CHECK(twist_deg(a.local.back()[LeftUpperArm], {1, 0, 0}) == Catch::Approx(40).margin(3));
  CHECK(twist_deg(a.local.back()[RightUpperArm], {-1, 0, 0}) < 1);
}

TEST_CASE("a straight leg takes its knee direction from the foot") {
  // Straight legs, both feet turned out 30° about the vertical: the knees follow the feet.
  auto l = truth(make_motion(Motion::stand, 0.2, kH, 0, 1));
  const Quat out_l = axis_angle({0, 1, 0}, 30 * kDeg), out_r = axis_angle({0, 1, 0}, -30 * kDeg);
  for (auto& h : l.halpe) {
    h[20] = h[24] + rotate(out_l, h[20] - h[24]);
    h[22] = h[24] + rotate(out_l, h[22] - h[24]);
    h[21] = h[25] + rotate(out_r, h[21] - h[25]);
    h[23] = h[25] + rotate(out_r, h[23] - h[25]);
  }
  const auto a = solve_rotations(l, kH).value();
  CHECK(twist_deg(a.local[0][LeftUpperLeg], {0, -1, 0}) == Catch::Approx(30).margin(3));
  CHECK(twist_deg(a.local[0][RightUpperLeg], {0, -1, 0}) == Catch::Approx(30).margin(3));
}
