#include "solve/solve_clip.h"
#include "synthetic_motion.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstring>

using namespace chaos;
using namespace chaos::test;

TEST_CASE("synthetic walk solves with planted feet and no flips") {
  const auto s = make_motion(Motion::walk_in_place, 3, 1.75f, 1, 5);
  const auto solved = solve_clip(s.times, s.track, {}, {}).value();
  REQUIRE(solved.anim.local.size() == s.times.size());
  const auto m = measure(solved);
  CHECK(m.foot_skate_m < 0.01f);
  CHECK(m.flips == 0);
}

TEST_CASE("solve_clip is bit-identical across runs") {
  const auto s = make_motion(Motion::walk_in_place, 2, 1.75f, 3, 7);
  const auto a = solve_clip(s.times, s.track, {}, {}).value(), b = solve_clip(s.times, s.track, {}, {}).value();
  REQUIRE(a.anim.local.size() == b.anim.local.size());
  CHECK(std::memcmp(a.anim.local.data(), b.anim.local.data(), a.anim.local.size() * sizeof(a.anim.local[0])) == 0);
  CHECK(std::memcmp(a.anim.root.data(), b.anim.root.data(), a.anim.root.size() * sizeof(Vec3)) == 0);
  CHECK(a.contacts == b.contacts);
}

TEST_CASE("a one-frame track solves to one frame") {
  const auto s = make_motion(Motion::stand, 1.0 / 30, 1.75f, 0, 1);
  REQUIRE(s.times.size() == 1);
  const auto solved = solve_clip(s.times, s.track, {}, {}).value();
  CHECK(solved.anim.local.size() == 1);
  CHECK(solved.contacts.size() == 1);
}

namespace {
// Rotates every 3D keypoint about the camera's vertical axis by deg_per_frame × frame (a camera pan).
std::vector<std::optional<Pose2D>> panned(std::vector<std::optional<Pose2D>> track, float deg_per_frame) {
  for (size_t f = 0; f < track.size(); ++f) {
    const Quat q = axis_angle({0, 1, 0}, deg_per_frame * static_cast<float>(f) * 3.14159265f / 180);
    for (Vec3& k : track[f]->kp3d) k = rotate(q, k);
  }
  return track;
}
}  // namespace

TEST_CASE("camera_moving flags a panning camera, not a fixed one or a walking subject") {
  const auto still = make_motion(Motion::stand, 2, 1.75f, 0, 1);
  CHECK_FALSE(camera_moving(still.track, {}));
  CHECK(camera_moving(panned(still.track, 1.0f), {}));
  auto walk = still.track;  // subject sidesteps 1.5 m/s in front of a fixed camera
  for (size_t f = 0; f < walk.size(); ++f)
    for (Vec3& k : walk[f]->kp3d) k.x += 0.05f * static_cast<float>(f);
  CHECK_FALSE(camera_moving(walk, {}));
}

TEST_CASE("visible-only: unseen legs rest and never plant; full body keeps them") {
  auto s = make_motion(Motion::walk_in_place, 2, 1.75f, 0, 5);
  for (auto& p : s.track)
    for (int j : {13, 14, 15, 16, 20, 21, 22, 23, 24, 25}) p->kp[j].score = 0.05f;  // knees down out of frame
  const auto visible = solve_clip(s.times, s.track, {}, {}).value();
  for (size_t f = 0; f < visible.anim.local.size(); ++f) {
    CHECK(angle_between(visible.anim.local[f][LeftLowerLeg], Quat{}) < 1e-4f);
    CHECK(visible.anim.confidence[f][LeftLowerLeg] == 0.0f);
    CHECK(visible.contacts[f] == 0);
  }
  SolveSettings full;
  full.full_body = true;
  const auto all = solve_clip(s.times, s.track, {}, full).value();
  float most = 0;
  for (const auto& q : all.anim.local) most = std::max(most, angle_between(q[LeftLowerLeg], Quat{}));
  CHECK(most > 0.2f);  // the knee bends in the walk
}

namespace {
// 60 frames at 30 Hz; bone b sits at a fixed pose turned by deg(f) degrees about z, every bone seen at conf.
template <class Deg> BodyAnim swaying(Bone b, Deg deg, float conf) {
  BodyAnim a;
  a.local.assign(60, {});
  a.confidence.assign(60, {});
  for (size_t f = 0; f < 60; ++f) {
    a.confidence[f].fill(1.0f);
    a.confidence[f][b] = conf;
    a.local[f][b] = axis_angle({1, 0, 0}, 0.6f) * axis_angle({0, 0, 1}, deg(static_cast<float>(f)) * 3.14159265f / 180);
  }
  return a;
}
bool held(const BodyAnim& a, Bone b) {  // frames past the blend all sit on one pose
  for (size_t f = 4; f < 56; ++f)
    if (angle_between(a.local[f][b], a.local[30][b]) > 1e-3f) return false;
  return true;
}
bool untouched(const BodyAnim& a, const BodyAnim& before, Bone b) {
  for (size_t f = 0; f < a.local.size(); ++f)
    if (angle_between(a.local[f][b], before.local[f][b]) > 1e-4f) return false;
  return true;
}
}  // namespace

TEST_CASE("hold_still_bones: a small sway is held on one pose without a pop") {
  const auto before = swaying(LeftHand, [](float f) { return 2 * std::sin(0.7f * f); }, 1.0f);
  BodyAnim a = before;
  hold_still_bones(a);
  CHECK(held(a, LeftHand));
  for (size_t f = 1; f < 60; ++f) CHECK(angle_between(a.local[f - 1][LeftHand], a.local[f][LeftHand]) < 0.1f);
}

TEST_CASE("hold_still_bones: a slow sweep is real motion and is kept") {
  const auto before = swaying(LeftHand, [](float f) { return 0.5f * f; }, 1.0f);
  BodyAnim a = before;
  hold_still_bones(a);
  CHECK(untouched(a, before, LeftHand));
}

TEST_CASE("hold_still_bones: a poorly seen wobble is held, the same wobble well seen is kept") {
  const auto wobble = [](float f) { return 6 * std::sin(0.9f * f); };
  BodyAnim dim = swaying(RightLowerLeg, wobble, 0.4f);
  hold_still_bones(dim);
  CHECK(held(dim, RightLowerLeg));
  const auto before = swaying(RightLowerLeg, wobble, 1.0f);
  BodyAnim clear = before;
  hold_still_bones(clear);
  CHECK(untouched(clear, before, RightLowerLeg));
}

TEST_CASE("hold_still_bones: a hold does not reach across a cut") {
  const auto before = swaying(LeftHand, [](float f) { return f < 30 ? 0.0f : 3.0f; }, 1.0f);
  BodyAnim a = before;
  a.cuts = {30};
  hold_still_bones(a);
  CHECK(untouched(a, before, LeftHand));
}

TEST_CASE("hold_still_bones: the limit can be widened or turned off") {
  const auto wobble = [](float f) { return 6 * std::sin(0.9f * f); };
  const auto before = swaying(RightLowerLeg, wobble, 1.0f);
  BodyAnim wide = before;
  hold_still_bones(wide, 8);
  CHECK(held(wide, RightLowerLeg));
  const auto sway = swaying(LeftHand, [](float f) { return 2 * std::sin(0.7f * f); }, 1.0f);
  BodyAnim off = sway;
  hold_still_bones(off, 0);
  CHECK(untouched(off, sway, LeftHand));
}
