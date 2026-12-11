#include "pose2d/subject_track.h"

#include <catch2/catch_test_macros.hpp>

#include <string>

namespace {
chaos::Pose2D at(float x, float score = 0.9f) {
  chaos::Pose2D p{};
  p.box = {x, 0, x + 100, 200};
  p.box_score = score;
  p.kp[0] = {x, 0, 1};  // marks which person this is
  return p;
}
float id(const std::optional<chaos::Pose2D>& p) { return p ? p->box[0] : -1; }
}  // namespace

TEST_CASE("track follows the chosen person by IoU") {
  std::vector<chaos::FrameDetections> f{{at(0), at(500)}, {at(505), at(5)}, {at(10), at(510)}};
  auto t = chaos::track_subject(f, {0, 1}, {});  // the person at x=500
  REQUIRE(t.has_value());
  REQUIRE(id((*t)[0]) == 500);
  REQUIRE(id((*t)[1]) == 505);
  REQUIRE(id((*t)[2]) == 510);
}

TEST_CASE("subject leaving the frame gives nullopt, then is re-found") {
  std::vector<chaos::FrameDetections> f{{at(0)}, {}, {at(20)}};  // IoU(0, 20) ≈ 0.67
  auto t = chaos::track_subject(f, {0, 0}, {}).value();
  REQUIRE(id(t[0]) == 0);
  REQUIRE_FALSE(t[1].has_value());
  REQUIRE(id(t[2]) == 20);
}

TEST_CASE("a far-away person is not taken as the subject") {
  std::vector<chaos::FrameDetections> f{{at(0)}, {at(400)}};
  auto t = chaos::track_subject(f, {0, 0}, {}).value();
  REQUIRE_FALSE(t[1].has_value());
}

TEST_CASE("tracking works backwards from a mid-clip choice") {
  std::vector<chaos::FrameDetections> f{{at(0), at(600)}, {at(5), at(605)}, {at(10), at(610)}};
  auto t = chaos::track_subject(f, {2, 1}, {}).value();
  REQUIRE(id(t[0]) == 600);
  REQUIRE(id(t[1]) == 605);
  REQUIRE(id(t[2]) == 610);
}

TEST_CASE("choice outside the clip is invalid_argument") {
  std::vector<chaos::FrameDetections> f{{at(0)}};
  REQUIRE(chaos::track_subject(f, {1, 0}, {}).error().code == chaos::Errc::invalid_argument);
  REQUIRE(chaos::track_subject(f, {0, 1}, {}).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("auto_subject: none, two people, one person") {
  std::vector<chaos::FrameDetections> none{{}, {}};
  REQUIRE(chaos::auto_subject(none).error().code == chaos::Errc::no_subject);

  std::vector<chaos::FrameDetections> two{{}, {at(0), at(500)}};
  auto r = chaos::auto_subject(two);
  REQUIRE(r.error().code == chaos::Errc::invalid_argument);
  REQUIRE(r.error().message.find('2') != std::string::npos);

  std::vector<chaos::FrameDetections> one{{}, {}, {at(0)}};
  auto c = chaos::auto_subject(one).value();
  REQUIRE(c.frame == 2);
  REQUIRE(c.index == 0);
}

namespace {
// A 3D pose: arms raised (raise > 0) or down; legs spread by `spread`. Root = mid hips at the origin.
chaos::Pose2D body(float x, float w, float raise, float spread, float shift_y = 0) {
  chaos::Pose2D p = at(x);
  p.box = {x, 0, x + w, 2 * w};
  p.has_3d = true;
  auto& k = p.kp3d;
  for (auto& v : k) v = {0, shift_y, 3};
  k[9] = {0.1f, shift_y, 3};                     // hips
  k[10] = {-0.1f, shift_y, 3};
  k[69] = {0, shift_y - 0.5f, 3};                // neck
  k[0] = {0, shift_y - 0.7f, 3};                 // nose
  k[5] = {0.2f, shift_y - 0.5f, 3};              // shoulders
  k[6] = {-0.2f, shift_y - 0.5f, 3};
  k[7] = {0.4f, shift_y - 0.5f - raise, 3};      // elbows
  k[8] = {-0.4f, shift_y - 0.5f - raise, 3};
  k[62] = {0.6f, shift_y - 0.5f - 2 * raise, 3};  // wrists
  k[41] = {-0.6f, shift_y - 0.5f - 2 * raise, 3};
  k[11] = {0.1f + spread, shift_y + 0.45f, 3};   // knees
  k[12] = {-0.1f - spread, shift_y + 0.45f, 3};
  k[13] = {0.1f + 2 * spread, shift_y + 0.9f, 3};  // ankles
  k[14] = {-0.1f - 2 * spread, shift_y + 0.9f, 3};
  return p;
}
}  // namespace

TEST_CASE("tracking keeps the subject when a larger box crosses it") {
  // Subject (arms up) drifts right; a bigger occluder (arms down, legs apart) overlaps more of its old box.
  std::vector<chaos::FrameDetections> f{{body(0, 100, 0.3f, 0)},
                                        {body(-10, 120, 0, 0.3f), body(50, 100, 0.3f, 0)}};
  auto t = chaos::track_subject(f, {0, 0}, {}).value();
  REQUIRE(t[1].has_value());
  CHECK(t[1]->box[0] == 50);
}

TEST_CASE("after a cut the subject is re-found by body proportions, not by box overlap") {
  // Shot 2 starts at frame 1: the subject is small and elsewhere; a stranger with longer legs sits on the old box.
  chaos::Pose2D stranger = body(0, 100, 0, 0);
  for (int j : {11, 12}) stranger.kp3d[j].y += 0.15f;
  for (int j : {13, 14}) stranger.kp3d[j].y += 0.35f;
  std::vector<chaos::FrameDetections> f{{body(0, 100, 0, 0)}, {stranger, body(600, 40, 0, 0)}};
  auto t = chaos::track_subject(f, {0, 0}, std::vector<int>{1}).value();
  REQUIRE(t[1].has_value());
  CHECK(t[1]->box[0] == 600);
}

TEST_CASE("a subject missing on the first frame after a cut is still re-found by proportions") {
  chaos::Pose2D stranger = body(0, 100, 0, 0);
  for (int j : {13, 14}) stranger.kp3d[j].y += 0.35f;
  std::vector<chaos::FrameDetections> f{{body(0, 100, 0, 0)}, {stranger}, {stranger, body(600, 40, 0, 0)}};
  auto t = chaos::track_subject(f, {0, 0}, std::vector<int>{1}).value();
  CHECK_FALSE(t[1].has_value());
  REQUIRE(t[2].has_value());
  CHECK(t[2]->box[0] == 600);
}

TEST_CASE("final: a box without 3D does not beat the subject's 3D match on overlap alone") {
  chaos::Pose2D stranger = at(10);  // high IoU, no 3D (low score)
  std::vector<chaos::FrameDetections> f{{body(0, 100, 0, 0)}, {stranger, body(40, 100, 0, 0)}};
  auto t = chaos::track_subject(f, {0, 0}, {}).value();
  REQUIRE(t[1].has_value());
  CHECK(t[1]->box[0] == 40);
}

TEST_CASE("final: a subject without 3D on the frame before a cut is still re-found") {
  chaos::Pose2D blurred = body(5, 100, 0, 0);
  blurred.has_3d = false;
  chaos::Pose2D stranger = body(0, 100, 0, 0);
  for (int j : {13, 14}) stranger.kp3d[j].y += 0.35f;
  std::vector<chaos::FrameDetections> f{{body(0, 100, 0, 0)}, {blurred}, {stranger, body(600, 40, 0, 0)}};
  auto t = chaos::track_subject(f, {0, 0}, std::vector<int>{2}).value();
  REQUIRE(t[2].has_value());
  CHECK(t[2]->box[0] == 600);
}

TEST_CASE("a 180-degree detection maps back to image coordinates") {
  chaos::Pose2D p = at(10);  // box {10, 0, 110, 200}, kp[0] at (10, 0)
  const chaos::Pose2D r = chaos::rotate180(p, 1000, 500);
  CHECK(r.box == std::array<float, 4>{890, 300, 990, 500});
  CHECK(r.kp[0].x == 990);
  CHECK(r.kp[0].y == 500);
}

TEST_CASE("merging keeps the stronger of two overlapping boxes and adds new ones") {
  chaos::FrameDetections upright{at(0, 0.4f)};
  chaos::merge_detections(upright, {at(5, 0.9f), at(500, 0.7f)});
  REQUIRE(upright.size() == 2);
  CHECK(upright[0].box[0] == 5);  // replaced, sorted by score
  CHECK(upright[1].box[0] == 500);
}

TEST_CASE("upside_down compares head and hip centre in image space") {
  chaos::Pose2D p{};
  p.kp[17] = {0, 100, 0.9f};
  p.kp[19] = {0, 300, 0.9f};
  CHECK_FALSE(chaos::upside_down(p));
  std::swap(p.kp[17], p.kp[19]);
  CHECK(chaos::upside_down(p));
}
