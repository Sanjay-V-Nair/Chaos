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
  auto t = chaos::track_subject(f, {0, 1});  // the person at x=500
  REQUIRE(t.has_value());
  REQUIRE(id((*t)[0]) == 500);
  REQUIRE(id((*t)[1]) == 505);
  REQUIRE(id((*t)[2]) == 510);
}

TEST_CASE("subject leaving the frame gives nullopt, then is re-found") {
  std::vector<chaos::FrameDetections> f{{at(0)}, {}, {at(20)}};  // IoU(0, 20) ≈ 0.67
  auto t = chaos::track_subject(f, {0, 0}).value();
  REQUIRE(id(t[0]) == 0);
  REQUIRE_FALSE(t[1].has_value());
  REQUIRE(id(t[2]) == 20);
}

TEST_CASE("a far-away person is not taken as the subject") {
  std::vector<chaos::FrameDetections> f{{at(0)}, {at(400)}};
  auto t = chaos::track_subject(f, {0, 0}).value();
  REQUIRE_FALSE(t[1].has_value());
}

TEST_CASE("tracking works backwards from a mid-clip choice") {
  std::vector<chaos::FrameDetections> f{{at(0), at(600)}, {at(5), at(605)}, {at(10), at(610)}};
  auto t = chaos::track_subject(f, {2, 1}).value();
  REQUIRE(id(t[0]) == 600);
  REQUIRE(id(t[1]) == 605);
  REQUIRE(id(t[2]) == 610);
}

TEST_CASE("choice outside the clip is invalid_argument") {
  std::vector<chaos::FrameDetections> f{{at(0)}};
  REQUIRE(chaos::track_subject(f, {1, 0}).error().code == chaos::Errc::invalid_argument);
  REQUIRE(chaos::track_subject(f, {0, 1}).error().code == chaos::Errc::invalid_argument);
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
