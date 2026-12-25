#include "solve/camera.h"
#include "solve/learned_lift.h"
#include "synthetic_motion.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace chaos;
using Catch::Approx;

namespace {

constexpr Camera kCam{1500, 640, 480};

FrameView seen_from(std::span<const Vec3, kBoneCount> joints, Vec3 t) {
  FrameView v;
  v.box_side = 500;
  for (size_t i = 0; i < kScoredBones.size(); ++i) {
    const auto px = project(kCam, joints[kScoredBones[i]], t);
    v.joints[i] = {static_cast<float>(px[0]), static_cast<float>(px[1]), 0.9f, {}};
  }
  return v;
}

}  // namespace

TEST_CASE("fit_camera recovers a known camera") {
  auto m = test::make_motion(test::Motion::walk_in_place, 2, 1.75f, 0, 1);
  test::make_perspective(m, kCam, 0, 1);
  const auto cam = fit_camera(m.track);
  REQUIRE(cam);
  CHECK(cam->f == Approx(1500).margin(1));
  CHECK(cam->cx == Approx(640).margin(1));
  CHECK(cam->cy == Approx(480).margin(1));
}

TEST_CASE("fit_camera needs 50 points") {
  auto m = test::make_motion(test::Motion::stand, 2.0 / 30, 1.75f, 0, 1);
  test::make_perspective(m, kCam, 0, 1);
  const auto cam = fit_camera(m.track);
  REQUIRE_FALSE(cam);
  CHECK(cam.error().code == Errc::invalid_argument);
}

TEST_CASE("fit_translation finds the camera offset") {
  const auto m = test::make_motion(test::Motion::walk_in_place, 0.2, 1.75f, 0, 1);
  const Vec3 t{0.2f, 0.1f, 4};
  FrameView v = seen_from(m.joints[3], t);
  const auto got = fit_translation(kCam, m.joints[3], v);
  REQUIRE(got);
  CHECK(length(*got - t) < 1e-3f);
  for (size_t i = 3; i < v.joints.size(); ++i) v.joints[i].score = 0;
  CHECK_FALSE(fit_translation(kCam, m.joints[3], v));
}

TEST_CASE("observe never borrows a frame across a cut") {
  auto m = test::make_motion(test::Motion::stand, 10.0 / 30, 1.75f, 0, 1);
  for (auto& p : m.track) p->box = {0, 0, 100, 300};
  m.track[5].reset();  // the first frame of shot 2
  for (size_t f = 0; f < 5; ++f) m.track[f]->kp[5].x = 1;
  const auto v = observe(m.times, m.track, std::vector<int>{5}, {30, 0, 10});
  REQUIRE(v.size() == 10);
  CHECK(v[4].joints[0].u == 1);
  CHECK(v[5].box_side == 0);
  CHECK(v[6].box_side == 300);
  CHECK(v[6].joints[0].u != 1);
  // Baked twice as fast: the sample between two shots still belongs to the first one.
  const auto fast = observe(m.times, m.track, std::vector<int>{5}, {60, 0, 19});
  CHECK(fast[9].joints[0].u == 1);
  CHECK(fast[10].box_side == 0);
}

TEST_CASE("observe leaves box_side 0 where nobody is tracked") {
  auto m = test::make_motion(test::Motion::stand, 4.0 / 30, 1.75f, 0, 1);
  for (auto& p : m.track) p->box = {0, 0, 100, 300};
  m.track[2].reset();
  m.track[1]->kp[9].score = 0.2f;  // left wrist, unseen
  const auto v = observe(m.times, m.track, {}, {30, 0, 4});
  CHECK(v[0].box_side == 300);
  CHECK(v[1].joints[2].score == 0);
  CHECK(v[2].box_side == 0);
}

TEST_CASE("baked_cuts are the cuts the solve reports") {
  const auto m = test::make_motion(test::Motion::walk_in_place, 2, 1.75f, 0, 1);
  std::vector<double> times;  // uneven source, resampled by the lift
  for (size_t f = 0; f < m.times.size(); ++f) times.push_back(static_cast<double>(f) / 23.0);
  const std::vector<int> cuts{0, 20, 41, 900};
  const auto lifted = learned_lift(times, m.track, cuts, 1.75f);
  REQUIRE(lifted);
  REQUIRE(lifted->cuts.size() == 2);
  CHECK(baked_cuts(times, cuts, {lifted->rate_hz, lifted->start_s, lifted->joints.size()}) == lifted->cuts);
}
