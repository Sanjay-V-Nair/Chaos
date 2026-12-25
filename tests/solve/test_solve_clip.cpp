#include "solve/solve_clip.h"
#include "solve/kinematics.h"
#include "solve/score.h"
#include "synthetic_motion.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <random>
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

namespace {

constexpr Camera kCam{1500, 640, 480};

// A walk whose 2D joints are right and whose 3D arms and one leg are off by a few centimetres.
Synthetic misjudged_walk(double seconds) {
  auto s = make_motion(Motion::walk_in_place, seconds, 1.75f, 0, 5);
  make_perspective(s, kCam, 1, 6);
  for (auto& p : s.track)
    for (const auto& [j, by] : {std::pair<int, Vec3>{7, {0, 0.05f, 0}}, {9, {0, 0.14f, 0}}, {8, {0, 0.05f, 0}}, {10, {0, 0.14f, 0}}, {13, {0.05f, 0, 0}}})
      p->kp3d[static_cast<size_t>(kHalpeToMhr[static_cast<size_t>(j)])] = p->kp3d[static_cast<size_t>(kHalpeToMhr[static_cast<size_t>(j)])] + by;
  return s;
}

float mean_err_pct(const SolvedClip& c, const Synthetic& s, std::span<const int> cuts = {}) {
  const auto views = observe(s.times, s.track, cuts, {c.anim.rate_hz, c.anim.start_s, c.anim.local.size()});
  std::vector<PosedFrame> frames(c.anim.local.size());
  for (size_t f = 0; f < frames.size(); ++f) frames[f].joints = forward_kinematics(c.anim.skel, c.anim.root[f], c.anim.local[f]);
  float sum = 0;
  for (const auto& v : score_video(frames, c.contacts, c.anim.cuts, kCam, views)) sum += v->err_pct;
  return sum / static_cast<float>(frames.size());
}

SolveSettings refined() {
  SolveSettings s;
  s.refine = true;
  return s;
}

}  // namespace

TEST_CASE("keep_refined applies the limits") {
  const ShotQuality before{3, 2.0f, 0.001f, 0};
  CHECK(keep_refined(before, {1, 2.19f, 0.0029f, 0}));
  CHECK_FALSE(keep_refined(before, {3, 2.0f, 0.001f, 0}));
  CHECK_FALSE(keep_refined(before, {1, 2.21f, 0.001f, 0}));
  CHECK_FALSE(keep_refined(before, {1, 2.0f, 0.0032f, 0}));
  CHECK_FALSE(keep_refined(before, {1, 2.0f, 0.001f, 1}));
  CHECK(keep_refined({3, 0.05f, 0, 0}, {1, 0.14f, 0, 0}));
  CHECK_FALSE(keep_refined({3, 0.05f, 0, 0}, {1, 0.16f, 0, 0}));
}

TEST_CASE("refine lowers the 2D error of a solved walk") {
  const auto s = misjudged_walk(2);
  const auto plain = solve_clip(s.times, s.track, {}, {}).value(), better = solve_clip(s.times, s.track, {}, refined()).value();
  CHECK(plain.refine.shots == 0);
  INFO(better.refine.note);
  CHECK(better.refine.shots == 1);
  REQUIRE(better.refine.kept == 1);
  const float before = mean_err_pct(plain, s), after = mean_err_pct(better, s);
  INFO("before " << before << " after " << after);
  CHECK(after < 0.6f * before);
  CHECK(measure(better).foot_skate_m <= measure(plain).foot_skate_m + 0.002f);
  CHECK(better.contacts == plain.contacts);
}

TEST_CASE("refine: garbage 2D points leave the shot as it was") {
  auto s = misjudged_walk(1);
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> any(0, 1000);
  for (auto& p : s.track)
    for (auto& k : p->kp) k.x = any(rng), k.y = any(rng);
  const auto plain = solve_clip(s.times, s.track, {}, {}).value(), kept = solve_clip(s.times, s.track, {}, refined()).value();
  CHECK(kept.refine.kept == 0);
  CHECK_FALSE(kept.refine.note.empty());
  CHECK(plain.anim.local == kept.anim.local);
  CHECK(plain.anim.root == kept.anim.root);
}

TEST_CASE("refine: two shots are refined apart") {
  auto s = misjudged_walk(4);
  const std::vector<int> cuts{60};
  for (size_t f = 60; f < s.track.size(); ++f) {  // the person stands elsewhere after the cut
    for (Vec3& k : s.track[f]->kp3d) k = k + Vec3{1, 0, 0.5f};
    for (int j = 0; j < kHalpeCount; ++j) {
      const auto px = project(kCam, s.halpe[f][static_cast<size_t>(j)] + Vec3{1, 0, -0.5f}, {0, 0, kCameraZ});
      s.track[f]->kp[static_cast<size_t>(j)].x = static_cast<float>(px[0]);
      s.track[f]->kp[static_cast<size_t>(j)].y = static_cast<float>(px[1]);
    }
  }
  const auto r = solve_clip(s.times, s.track, cuts, refined()).value();
  INFO(r.refine.note);
  CHECK(r.refine.shots == 2);
  CHECK(r.refine.kept == 2);
  CHECK(r.anim.cuts == cuts);
  CHECK(mean_err_pct(r, s, cuts) < 0.6f * mean_err_pct(solve_clip(s.times, s.track, cuts, {}).value(), s, cuts));
  // The second shot alone refines to the same angles: nothing leaks over the cut.
  const std::vector<double> t2(s.times.begin() + 60, s.times.end());
  const std::vector<std::optional<Pose2D>> k2(s.track.begin() + 60, s.track.end());
  const auto alone = solve_clip(t2, k2, {}, refined()).value();
  for (size_t f = 0; f < 60; ++f) CHECK(angle_between(alone.anim.local[f][LeftUpperArm], r.anim.local[60 + f][LeftUpperArm]) < 0.05f);
}

TEST_CASE("refine keeps unseen legs at rest") {
  auto s = misjudged_walk(1);
  for (auto& p : s.track)
    for (int j : {13, 14, 15, 16, 20, 21, 22, 23, 24, 25}) p->kp[static_cast<size_t>(j)].score = 0.1f;
  const auto plain = solve_clip(s.times, s.track, {}, {}).value(), r = solve_clip(s.times, s.track, {}, refined()).value();
  CHECK(r.refine.kept == 1);
  for (size_t f = 0; f < r.anim.local.size(); ++f)
    for (int b : {LeftLowerLeg, RightLowerLeg, LeftFoot, RightFoot}) CHECK(angle_between(r.anim.local[f][b], plain.anim.local[f][b]) < 1e-3f);
}

TEST_CASE("refine: cancel is an error, a missing camera is not") {
  const std::atomic<bool> cancel{true};
  auto set = refined();
  set.hooks.cancel = &cancel;
  const auto s = misjudged_walk(1);
  const auto stopped = solve_clip(s.times, s.track, {}, set);
  REQUIRE_FALSE(stopped);
  CHECK(stopped.error().code == Errc::cancelled);
  const auto one = make_motion(Motion::stand, 1.0 / 30, 1.75f, 0, 1);
  const auto r = solve_clip(one.times, one.track, {}, refined());
  REQUIRE(r);
  CHECK(r->refine.kept == 0);
  CHECK(r->refine.note == "too few points to find the camera");
}
