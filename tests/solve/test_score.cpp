#include "solve/score.h"
#include "solve/kinematics.h"
#include "synthetic_motion.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

using namespace chaos;
using Catch::Approx;

namespace {

constexpr Camera kCam{1500, 640, 480};
constexpr Vec3 kT{0.1f, 0.9f, 4};
constexpr float kDeg = std::numbers::pi_v<float> / 180;

PosedFrame posed(const std::array<Vec3, kBoneCount>& j) {
  PosedFrame p{j, {}};
  p.mapped.fill(true);
  return p;
}

// What a perfect detector and network report for these joints.
FrameView view_of(const std::array<Vec3, kBoneCount>& j) {
  FrameView v;
  v.box_side = 600;
  v.has_3d = true;
  for (size_t i = 0; i < kScoredBones.size(); ++i) {
    const Vec3 p = j[kScoredBones[i]];
    const auto px = project(kCam, p, kT);
    v.joints[i] = {static_cast<float>(px[0]), static_cast<float>(px[1]), 0.9f, p};
  }
  return v;
}

std::array<Vec3, kBoneCount> walk_pose() { return test::make_motion(test::Motion::walk_in_place, 1, 1.75f, 0, 1).joints[8]; }

VideoScore video_one(const std::array<Vec3, kBoneCount>& j, const FrameView& v) {
  const std::vector<PosedFrame> f{posed(j)};
  const std::vector<FrameView> views{v};
  const auto s = score_video(f, Contacts{0}, {}, kCam, views);
  REQUIRE(s.size() == 1);
  REQUIRE(s[0]);
  return *s[0];
}

RigScore rig_one(const std::array<Vec3, kBoneCount>& j, float metres, const FrameView& v) {
  const std::vector<PosedFrame> f{posed(j)};
  const std::vector<FrameView> views{v};
  const auto s = score_rig(f, metres, Contacts{0}, {}, kCam, views);
  REQUIRE(s.size() == 1);
  REQUIRE(s[0]);
  return *s[0];
}

}  // namespace

TEST_CASE("score: a perfect pose scores 100") {
  const auto j = walk_pose();
  const auto s = video_one(j, view_of(j));
  CHECK(s.err_pct < 0.05f);
  CHECK(s.match > 99);
  CHECK(s.pos_cm < 0.1f);
  CHECK(s.dir_deg < 0.1f);
  CHECK(s.bend_deg < 0.1f);
}

TEST_CASE("score: a known 2D offset scores as defined") {
  const auto j = walk_pose();
  FrameView v = view_of(j);
  v.joints[2].v += 0.07f * v.box_side;
  v.joints[5].v -= 0.07f * v.box_side;  // opposite ways, so the camera offset cannot absorb them
  const auto s = video_one(j, v);
  CHECK(s.err_pct == Approx(1.0f).margin(0.25f));
  CHECK(s.err_px == Approx(s.err_pct * 6).margin(0.01f));
  CHECK(s.match == Approx(100 * (1 - s.err_pct / 8)).margin(0.01f));
}

TEST_CASE("score: Procrustes ignores scale, turn and offset") {
  const auto j = walk_pose();
  FrameView v = view_of(j);
  const Quat turn = axis_angle({0, 1, 0}, 40 * kDeg);
  for (auto& s : v.joints) s.net = rotate(turn, s.net) * 1.3f + Vec3{1, 2, -5};
  CHECK(video_one(j, v).pos_cm < 0.1f);
  for (size_t i = 0; i < 7; ++i) v.joints[i].net = v.joints[i].net + Vec3{0.3f, 0, 0};
  CHECK(video_one(j, v).pos_cm > 2);
}

TEST_CASE("score: a bent elbow shows in bend and direction") {
  const auto j = walk_pose();  // arms straight out along x
  FrameView v = view_of(j);
  v.joints[2].net = v.joints[1].net + rotate(axis_angle({0, 0, 1}, 20 * kDeg), v.joints[2].net - v.joints[1].net);
  const auto s = video_one(j, v);
  CHECK(s.bend_deg == Approx(5).margin(0.5f));   // one of four hinges
  CHECK(s.dir_deg == Approx(2.5f).margin(0.3f));  // one of eight limbs
}

TEST_CASE("score: rig match falls with limb direction, not with proportions") {
  const auto j = walk_pose();
  const FrameView v = view_of(j);
  auto big = j;  // same directions, thighs and shins 20% longer, twice the size
  for (const auto& [hip, toe] : {std::pair<int, int>{LeftUpperLeg, LeftToes}, {RightUpperLeg, RightToes}})
    for (int b = hip + 1; b <= toe; ++b) big[b] = big[b - 1] + (j[b] - j[b - 1]) * 1.2f;
  for (Vec3& p : big) p = p * 2;
  const auto good = rig_one(big, 0.5f, v);
  CHECK(good.dir_deg < 3);
  auto off = big;
  const Quat turn = axis_angle({0, 0, 1}, 60 * kDeg);
  for (int b : {LeftLowerArm, LeftHand}) off[b] = big[LeftUpperArm] + rotate(turn, big[b] - big[LeftUpperArm]);
  const auto bad = rig_one(off, 0.5f, v);
  CHECK(bad.dir_deg > good.dir_deg + 5);
  CHECK(bad.match < good.match - 15);
}

TEST_CASE("score: rig match falls when a planted foot slides") {
  const auto j = walk_pose();
  auto slid = j;
  for (Vec3& p : slid) p.x += 0.05f;
  const std::vector<PosedFrame> f{posed(j), posed(slid), posed(slid)};
  const std::vector<FrameView> views{view_of(j), view_of(slid), view_of(slid)};
  auto s = score_rig(f, 1, Contacts{1, 1, 1}, {}, kCam, views);
  CHECK(s[0]->slide_cm == 0);
  CHECK(s[1]->slide_cm == Approx(5).margin(0.1f));
  CHECK(s[1]->match <= 50.5f);
  s = score_rig(f, 1, Contacts{1, 1, 1}, std::vector<int>{1}, kCam, views);  // a cut starts a new run
  CHECK(s[1]->slide_cm == 0);
  const auto v = score_video(f, Contacts{1, 1, 1}, {}, kCam, views);
  CHECK(v[0]->feet_hold);
  CHECK_FALSE(v[1]->feet_hold);
}

TEST_CASE("score: a frame without the subject has no score") {
  const auto j = walk_pose();
  FrameView few = view_of(j), flat = view_of(j);
  for (size_t i = 3; i < few.joints.size(); ++i) few.joints[i].score = 0;
  flat.has_3d = false;
  const std::vector<PosedFrame> f(3, posed(j));
  const std::vector<FrameView> views{FrameView{}, few, flat};
  const auto s = score_video(f, Contacts{0, 0, 0}, {}, kCam, views);
  CHECK_FALSE(s[0]);
  CHECK_FALSE(s[1]);
  REQUIRE(s[2]);
  CHECK(s[2]->pos_cm == -1);
  CHECK(s[2]->dir_deg == -1);
  CHECK(s[2]->bend_deg == -1);
  CHECK(mean_match(s) == s[2]->match);
  CHECK(mean_match(std::vector<std::optional<VideoScore>>{std::nullopt}) == -1);
  std::vector<PosedFrame> bare{posed(j)};
  bare[0].mapped.fill(false);
  CHECK_FALSE(score_rig(bare, 1, Contacts{0}, {}, kCam, std::vector{view_of(j)})[0]);
}
