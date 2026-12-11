#include "solve/learned_lift.h"
#include "synthetic_motion.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <random>

using namespace chaos;
using chaos::test::make_motion;
using chaos::test::Motion;

namespace {

// World (y up, z toward camera) → camera (y down, z away), camera 4 m in front of the origin.
Vec3 to_camera(const Vec3& w) { return {w.x, -w.y, chaos::test::kCameraZ - w.z}; }

// Synthetic world Halpe points → tracked detections carrying SAM-style 3D keypoints with Gaussian noise.
std::vector<std::optional<Pose2D>> as_sam_track(const std::vector<std::array<Vec3, kHalpeCount>>& halpe, float sigma_m,
                                                std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> noise(0, sigma_m);
  std::vector<std::optional<Pose2D>> out;
  for (const auto& h : halpe) {
    Pose2D p{};
    p.box = {0, 0, 100, 200};
    p.box_score = 0.9f;
    p.has_3d = true;
    for (auto& k : p.kp) k = {0, 0, 0.9f};
    for (int j = 0; j < kHalpeCount; ++j) {
      if (chaos::test::kHalpeToMhr[j] < 0) continue;
      const Vec3 c = to_camera(h[j]);
      p.kp3d[chaos::test::kHalpeToMhr[j]] = {c.x + noise(rng), c.y + noise(rng), c.z + noise(rng)};
    }
    out.push_back(p);
  }
  return out;
}

float rms_after_translation(const Lifted3D& l, const std::vector<std::array<Vec3, kHalpeCount>>& truth) {
  // Joints compared: shoulders, elbows, wrists, hips, knees, ankles.
  const int js[] = {5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
  Vec3 mean{0, 0, 0};
  int n = 0;
  for (size_t f = 0; f < truth.size(); ++f)
    for (int j : js) {
      mean = mean + (l.halpe[f][j] - truth[f][j]);
      ++n;
    }
  mean = mean * (1.0f / n);
  double sum = 0;
  for (size_t f = 0; f < truth.size(); ++f)
    for (int j : js) {
      const Vec3 d = l.halpe[f][j] - truth[f][j] - mean;
      sum += dot(d, d);
    }
  return static_cast<float>(std::sqrt(sum / n));
}

}  // namespace

TEST_CASE("learned lift: noisy SAM keypoints of a walk filter to within 1.5 cm of the truth") {
  const auto s = make_motion(Motion::walk_in_place, 3, 1.75f, 0, 5);
  const auto track = as_sam_track(s.halpe, 0.02f / std::sqrt(3.0f), 11);  // 2 cm RMS in 3D
  auto l = learned_lift(s.times, track, {}, 1.75f);
  REQUIRE(l.has_value());
  REQUIRE(l->halpe.size() == s.halpe.size());
  CHECK(rms_after_translation(*l, s.halpe) < 0.015f);
  CHECK(l->cuts.empty());
}

TEST_CASE("learned lift: a cut splits filtering into two shots") {
  // Shot 1 (frames 0-29) arms down, shot 2 (30-59) arms raised: an instant change at the cut.
  const auto down = make_motion(Motion::stand, 1, 1.75f, 0, 1);
  const auto up = make_motion(Motion::arm_raise, 3, 1.75f, 0, 1);  // late frames: arms up
  std::vector<std::array<Vec3, kHalpeCount>> h(down.halpe.begin(), down.halpe.begin() + 30);
  h.insert(h.end(), up.halpe.end() - 30, up.halpe.end());
  std::vector<double> times;
  for (int i = 0; i < 60; ++i) times.push_back(i / 30.0);
  auto l = learned_lift(times, as_sam_track(h, 0, 1), std::vector<int>{30}, 1.75f);
  REQUIRE(l.has_value());
  REQUIRE(l->cuts == std::vector<int>{30});
  // Left wrist height relative to the left shoulder: unchanged right up to the cut, and right after it.
  auto rel = [&](size_t f) { return l->halpe[f][9].y - l->halpe[f][5].y; };
  auto truth = [&](size_t f) { return h[f][9].y - h[f][5].y; };
  CHECK(std::fabs(rel(29) - truth(29)) < 0.01f);
  CHECK(std::fabs(rel(30) - truth(30)) < 0.01f);
}

TEST_CASE("learned lift: an upside-down body stays upside down") {
  auto s = make_motion(Motion::stand, 1, 1.75f, 0, 1);
  for (auto& f : s.halpe)
    for (auto& p : f) p = {p.x, 2.0f - p.y, p.z};  // flipped about y = 1 m
  auto l = learned_lift(s.times, as_sam_track(s.halpe, 0, 1), {}, 1.75f);
  REQUIRE(l.has_value());
  for (const auto& f : l->halpe) CHECK(f[0].y < f[19].y);  // nose below the hip centre
  float lowest = 1e9f;  // and the shot rests on the floor, not below it
  for (const auto& f : l->halpe)
    for (const auto& p : f) lowest = std::min(lowest, p.y);
  CHECK(std::fabs(lowest) < 0.02f);
}

TEST_CASE("learned lift: frames without 3D are filled, a track with none is no_subject") {
  const auto s = make_motion(Motion::walk_in_place, 1, 1.75f, 0, 5);
  auto track = as_sam_track(s.halpe, 0, 1);
  for (int f = 10; f < 14; ++f) track[f].reset();
  auto l = learned_lift(s.times, track, {}, 1.75f);
  REQUIRE(l.has_value());
  CHECK(l->halpe.size() == s.halpe.size());
  CHECK(l->confidence[12][Hips] <= 0.3f);  // filled, drawn amber
  for (auto& p : track) p.reset();
  CHECK(learned_lift(s.times, track, {}, 1.75f).error().code == Errc::no_subject);
}

TEST_CASE("learned lift: uneven times resample onto a uniform grid, a single frame stays one sample") {
  const auto s = make_motion(Motion::stand, 0.2, 1.75f, 0, 1);
  const std::vector<double> times{0, 1 / 30.0, 3 / 30.0, 4 / 30.0};  // frame 2 dropped
  std::vector<std::optional<Pose2D>> track(s.track.begin(), s.track.begin() + 4);
  auto r = learned_lift(times, track, {}, 1.75f);
  REQUIRE(r.has_value());
  CHECK(r->rate_hz == 30);
  CHECK(r->halpe.size() == 5);
  auto one = learned_lift(std::vector<double>{0.5}, std::span(track).first(1), {}, 1.75f);
  REQUIRE(one.has_value());
  CHECK(one->halpe.size() == 1);
  CHECK(one->start_s == 0.5);
}

TEST_CASE("learned lift: duplicate and backwards timestamps give finite points") {
  const auto s = make_motion(Motion::walk_in_place, 0.3, 1.75f, 0, 1);
  std::vector<double> t{0.0, 1 / 30.0, 1 / 30.0, 2 / 30.0, 1 / 30.0, 4 / 30.0};
  std::vector<std::optional<Pose2D>> track(s.track.begin(), s.track.begin() + 6);
  track[3].reset();  // a gap right after the duplicate time
  const auto r = learned_lift(t, track, {}, 1.75f);
  REQUIRE(r.has_value());
  for (const auto& f : r->halpe)
    for (const auto& k : f) CHECK((std::isfinite(k.x) && std::isfinite(k.y) && std::isfinite(k.z)));
}

TEST_CASE("learned lift: elbow fronts come from the cubital fossa and olecranon, in world axes") {
  const auto s = make_motion(Motion::stand, 0.2, 1.75f, 0, 1);
  auto track = as_sam_track(s.halpe, 0, 1);
  for (auto& p : track) {
    p->kp3d[63] = p->kp3d[7] + Vec3{0, 0, 0.03f};   // left olecranon: behind the elbow (away from the camera)
    p->kp3d[65] = p->kp3d[7] + Vec3{0, 0, -0.03f};  // left cubital fossa: in front
    p->kp3d[64] = p->kp3d[8];
    p->kp3d[66] = p->kp3d[8];
  }
  auto l = learned_lift(s.times, track, {}, 1.75f);
  REQUIRE(l.has_value());
  REQUIRE(l->elbow_front.size() == l->halpe.size());
  CHECK(l->elbow_front[0][0].z > 0.03f);  // world +z faces the camera
  CHECK(length(l->elbow_front[0][1]) < 1e-3f);
}
