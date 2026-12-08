#include "solve/naive_lift.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstring>

using Catch::Approx;

namespace {
// Standing figure: head y=100, heels y=450, hip at (hip_x, 300); every joint score 0.9.
chaos::Pose2D standing(float hip_x = 300) {
  chaos::Pose2D p{};
  for (auto& k : p.kp) k = {hip_x, 300, 0.9f};
  p.kp[17] = {hip_x, 100, 0.9f};       // head
  p.kp[24] = {hip_x - 20, 450, 0.9f};  // left heel
  p.kp[25] = {hip_x + 20, 450, 0.9f};  // right heel
  p.box = {hip_x - 50, 90, hip_x + 50, 460};
  p.box_score = 0.9f;
  return p;
}
}  // namespace

TEST_CASE("standing figure is scaled to subject height") {
  std::vector<double> t{0, 0.1};
  std::vector<std::optional<chaos::Pose2D>> track{standing(), standing()};
  auto c = chaos::naive_lift(t, track);
  REQUIRE(c.has_value());
  REQUIRE(c->joints.size() == 2);
  REQUIRE(c->times == t);
  REQUIRE(c->joints[0][17].y == Approx(1.75f));  // head
  REQUIRE(c->joints[0][24].y == Approx(0.0f).margin(1e-6));
  REQUIRE(c->joints[0][19].x == Approx(0.0f).margin(1e-6));  // hip is the origin
  REQUIRE(c->joints[0][19].y == Approx(0.75f));              // (450-300)/350*1.75
  REQUIRE(c->joints[0][25].x == Approx(0.1f));               // 20 px * 0.005
  for (const auto& j : c->joints[1]) REQUIRE(j.z == 0.0f);
  REQUIRE(c->confidence[0][17] == Approx(0.9f));
}

TEST_CASE("missing middle frame carries the previous pose with confidence 0") {
  std::vector<double> t{0, 0.1, 0.2};
  std::vector<std::optional<chaos::Pose2D>> track{standing(300), std::nullopt, standing(310)};
  auto c = chaos::naive_lift(t, track).value();
  REQUIRE(c.joints[1][19].x == c.joints[0][19].x);
  for (float conf : c.confidence[1]) REQUIRE(conf == 0.0f);
  REQUIRE(c.joints[2][19].x == Approx(0.05f));  // 10 px * 0.005
}

TEST_CASE("leading missing frames take the first valid pose") {
  std::vector<double> t{0, 0.1, 0.2};
  std::vector<std::optional<chaos::Pose2D>> track{std::nullopt, std::nullopt, standing()};
  auto c = chaos::naive_lift(t, track).value();
  REQUIRE(c.joints[0][17].y == Approx(1.75f));
  REQUIRE(c.confidence[0][17] == 0.0f);
  REQUIRE(c.confidence[2][17] == Approx(0.9f));
}

TEST_CASE("low-score joint keeps position, confidence 0") {
  auto p = standing();
  p.kp[9] = {350, 200, 0.1f};
  std::vector<double> t{0};
  std::vector<std::optional<chaos::Pose2D>> track{p};
  auto c = chaos::naive_lift(t, track).value();
  REQUIRE(c.joints[0][9].x == Approx(0.25f));
  REQUIRE(c.confidence[0][9] == 0.0f);
}

TEST_CASE("all frames missing is no_subject") {
  std::vector<double> t{0, 0.1};
  std::vector<std::optional<chaos::Pose2D>> track{std::nullopt, std::nullopt};
  REQUIRE(chaos::naive_lift(t, track).error().code == chaos::Errc::no_subject);
}

TEST_CASE("height 3.0 is invalid_argument") {
  std::vector<double> t{0};
  std::vector<std::optional<chaos::Pose2D>> track{standing()};
  REQUIRE(chaos::naive_lift(t, track, 3.0f).error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("same input gives bit-identical output") {
  std::vector<double> t{0, 0.1};
  std::vector<std::optional<chaos::Pose2D>> track{standing(300), standing(320)};
  auto a = chaos::naive_lift(t, track).value();
  auto b = chaos::naive_lift(t, track).value();
  REQUIRE(std::memcmp(a.joints.data(), b.joints.data(), a.joints.size() * sizeof(a.joints[0])) == 0);
}

// Body 350 px tall (head 100, floor 450). Ankles sit 3.9 % of height above the floor, the nose at 92 %.
TEST_CASE("weak heels: scale and floor come from the ankles, heels are inferred") {
  auto p = standing();
  p.kp[24].score = p.kp[25].score = 0.1f;
  p.kp[15] = {280, 450 - 0.039f * 350, 0.9f};
  p.kp[16] = {320, 450 - 0.039f * 350, 0.9f};
  std::vector<double> t{0};
  std::vector<std::optional<chaos::Pose2D>> track{p};
  auto c = chaos::naive_lift(t, track);
  REQUIRE(c.has_value());
  CHECK(c->joints[0][17].y == Approx(1.75f).margin(1e-3));
  CHECK(c->joints[0][24].y == Approx(0.0f).margin(1e-3));  // heel put under the ankle, on the floor
  CHECK(c->joints[0][24].x == Approx(c->joints[0][15].x));
  CHECK(c->confidence[0][24] > 0.0f);
  CHECK(c->confidence[0][24] < 0.5f);  // inferred: drawn amber
}

TEST_CASE("face down: the nose stands in for the head") {
  auto p = standing();
  p.kp[17].score = 0.1f;
  p.kp[0] = {300, 450 - 0.92f * 350, 0.9f};
  std::vector<double> t{0};
  std::vector<std::optional<chaos::Pose2D>> track{p};
  auto c = chaos::naive_lift(t, track);
  REQUIRE(c.has_value());
  CHECK(c->joints[0][0].y == Approx(0.92f * 1.75f).margin(1e-3));
  CHECK(c->joints[0][17].y == Approx(1.75f).margin(1e-3));  // head inferred above the nose
  CHECK(c->confidence[0][17] > 0.0f);
  CHECK(c->confidence[0][17] < 0.5f);
}
