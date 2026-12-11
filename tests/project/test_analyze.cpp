#include "../media/synth_video.h"
#include "../solve/synthetic_motion.h"
#include "body3d/body_estimator.h"
#include "codec/clip_v0.h"
#include "project/analyze.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <string>

#include <unistd.h>

namespace fs = std::filesystem;

namespace {
std::unique_ptr<chaos::PoseEstimator> cpu_estimator() {
  auto est = chaos::PoseEstimator::create({CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX}, {.coreml = false});
  REQUIRE(est.has_value());
  return std::move(*est);
}

chaos::BodyEstimator& body_estimator() {
  static auto est = chaos::BodyEstimator::create(CHAOS_SAM3DB_DIR);
  REQUIRE(est.has_value());
  return **est;
}

fs::path synth_clip(int frames) {
  static int n = 0;
  fs::path p = fs::temp_directory_path() / ("chaos_an_" + std::to_string(::getpid()) + "_" + std::to_string(n++) + ".mp4");
  std::vector<double> t;
  for (int i = 0; i < frames; ++i) t.push_back(i / 10.0);
  chaos::test::write_test_video(p, 64, 48, t);
  return p;
}

chaos::Pose2D standing(float hip_x) {
  chaos::Pose2D p{};
  for (auto& k : p.kp) k = {hip_x, 300, 0.9f};
  p.kp[17] = {hip_x, 100, 0.9f};
  p.kp[24] = {hip_x - 20, 450, 0.9f};
  p.kp[25] = {hip_x + 20, 450, 0.9f};
  p.box = {hip_x - 50, 90, hip_x + 50, 460};
  p.box_score = 0.9f;
  // 3D: the synthetic standing pose, shifted sideways with the box.
  static const chaos::Pose2D stand = *chaos::test::make_motion(chaos::test::Motion::stand, 0.1, 1.75f, 0, 1).track[0];
  p.has_3d = true;
  p.kp3d = stand.kp3d;
  for (auto& k : p.kp3d) k.x += hip_x / 300;
  return p;
}
}  // namespace

TEST_CASE("analyze synthetic clip: every frame, no people") {
  auto clip = synth_clip(10);
  auto est = cpu_estimator();
  chaos::Progress progress;
  auto cache = chaos::analyze_video(clip, "0123456789abcdef", *est, body_estimator(), progress);
  fs::remove(clip);
  REQUIRE(cache.has_value());
  REQUIRE(cache->source_hash == "0123456789abcdef");
  REQUIRE(cache->frames.size() == 10);
  REQUIRE(cache->times.size() == 10);
  for (size_t i = 0; i < 10; ++i) {
    REQUIRE(cache->frames[i].empty());
    REQUIRE(std::abs(cache->times[i] - i / 10.0) < 0.001);
  }
  REQUIRE(progress.fraction.load() == 1.0f);
}

TEST_CASE("analysis adds SAM 3D Body keypoints to confident boxes") {
  auto est = cpu_estimator();
  chaos::Progress progress;
  auto cache = chaos::analyze_video(CHAOS_DEMO_IMAGE, "0123456789abcdef", *est, body_estimator(), progress);
  REQUIRE(cache.has_value());
  REQUIRE(cache->frames.size() == 1);
  REQUIRE_FALSE(cache->frames[0].empty());
  const chaos::Pose2D& p = cache->frames[0][0];
  REQUIRE(p.box_score >= 0.5f);
  REQUIRE(p.has_3d);
  CHECK(p.kp3d[0].z > 0.5f);         // in front of the camera
  CHECK(p.kp3d[0].y < p.kp3d[13].y);  // nose above left ankle (y down)
  CHECK(cache->cuts.empty());
}

TEST_CASE("cancel stops within one frame and returns cancelled") {
  auto clip = synth_clip(10);
  auto est = cpu_estimator();
  chaos::Progress progress;
  progress.cancel = true;
  auto cache = chaos::analyze_video(clip, "0123456789abcdef", *est, body_estimator(), progress);
  fs::remove(clip);
  REQUIRE(cache.error().code == chaos::Errc::cancelled);
  REQUIRE(progress.fraction.load() < 1.0f);
}

TEST_CASE("bake with no subject anywhere is no_subject") {
  chaos::DetectionCache cache{"0123456789abcdef", {0.0, 0.1}, {{}, {}}};
  REQUIRE(chaos::bake_clip(cache, chaos::SessionModel{}).error().code == chaos::Errc::no_subject);
}

TEST_CASE("bake with two people and no choice asks for one") {
  chaos::DetectionCache cache{"0123456789abcdef", {0.0}, {{standing(300), standing(900)}}};
  REQUIRE(chaos::bake_clip(cache, chaos::SessionModel{}).error().code == chaos::Errc::invalid_argument);
  chaos::SessionModel s;
  s.subject = chaos::SubjectChoice{0, 1};
  auto clip = chaos::bake_clip(cache, s);
  REQUIRE(clip.has_value());
  REQUIRE(clip->bone_names.size() == 22);
  REQUIRE(clip->bone_names[0] == "Hips");
  REQUIRE(clip->parents[0] == -1);
  REQUIRE(clip->frames() == 1);
  REQUIRE(clip->meta.find("source_hash=0123456789abcdef\n") != std::string::npos);
  REQUIRE(clip->meta.find("solver=phase2b\n") != std::string::npos);
  REQUIRE(clip->meta.find("hold_deg=4\n") != std::string::npos);
}

TEST_CASE("bake is deterministic") {
  chaos::DetectionCache cache{"0123456789abcdef", {0.0, 0.1, 0.2}, {{standing(300)}, {}, {standing(310)}}};
  chaos::SessionModel s;
  s.subject_height_m = 1.6f;
  auto a = chaos::encode_clip_v0(chaos::bake_clip(cache, s).value()).value();
  auto b = chaos::encode_clip_v0(chaos::bake_clip(cache, s).value()).value();
  REQUIRE(a == b);
}

TEST_CASE("a still subject in a clip with other people gets a warning") {
  chaos::DetectionCache cache{"0123456789abcdef", {0.0, 0.1}, {{standing(300), standing(900)}, {standing(305), standing(900)}}};
  chaos::SessionModel s;
  s.subject = chaos::SubjectChoice{0, 0};
  CHECK_FALSE(chaos::still_subject_warning(cache, s).empty());
  cache.times.push_back(0.2);
  cache.frames[1][0] = standing(350);
  cache.frames.push_back({standing(400), standing(900)});  // 100 px against a 370 px box: fine
  CHECK(chaos::still_subject_warning(cache, s).empty());
  cache.times.pop_back();
  cache.frames.pop_back();
  cache.frames[1][0] = standing(305);
  cache.frames[0].pop_back();  // alone in the clip: nothing to confuse it with
  cache.frames[1].pop_back();
  s.subject.reset();
  CHECK(chaos::still_subject_warning(cache, s).empty());
}

TEST_CASE("track_boxes adds a drawn-box detection with 2D and 3D, replacing an earlier one") {
  auto est = cpu_estimator();
  chaos::Progress progress;
  auto cache = chaos::analyze_video(CHAOS_DEMO_IMAGE, "0123456789abcdef", *est, body_estimator(), progress);
  REQUIRE(cache.has_value());
  const auto box = cache->frames[0][0].box;
  const std::vector<chaos::SubjectBox> keys{{0, box}};
  auto once = chaos::track_boxes(CHAOS_DEMO_IMAGE, *cache, keys, *est, body_estimator(), progress);
  REQUIRE(once.has_value());
  REQUIRE(once->frames[0].size() == cache->frames[0].size() + 1);
  const chaos::Pose2D& d = once->frames[0][0];
  CHECK(d.box_score == chaos::kDrawnBoxScore);
  CHECK(d.has_3d);
  CHECK(d.kp[0].score > 0.3f);
  auto twice = chaos::track_boxes(CHAOS_DEMO_IMAGE, *once, keys, *est, body_estimator(), progress);
  REQUIRE(twice.has_value());
  CHECK(twice->frames[0].size() == once->frames[0].size());
}

TEST_CASE("fast analysis skips 3D on weak boxes; deep analysis runs it on every box") {
  CHECK(chaos::wants_3d(0.5f, false));
  CHECK_FALSE(chaos::wants_3d(0.49f, false));
  CHECK(chaos::wants_3d(0.31f, true));
}

TEST_CASE("deep analysis of an upright image finds the same person with 3D") {
  auto est = cpu_estimator();
  chaos::Progress progress;
  auto fast = chaos::analyze_video(CHAOS_DEMO_IMAGE, "0123456789abcdef", *est, body_estimator(), progress);
  auto deep = chaos::analyze_video(CHAOS_DEMO_IMAGE, "0123456789abcdef", *est, body_estimator(), progress, true);
  REQUIRE(fast.has_value());
  REQUIRE(deep.has_value());
  REQUIRE(deep->frames[0].size() == fast->frames[0].size());  // turned pass adds no upright duplicates
  for (const auto& p : deep->frames[0]) CHECK(p.has_3d);
}

TEST_CASE("bundle step doubles to 8 while bundles pass and falls back to 1") {
  CHECK(chaos::next_bundle_step(1, true) == 2);
  CHECK(chaos::next_bundle_step(4, true) == 8);
  CHECK(chaos::next_bundle_step(8, true) == 8);
  CHECK(chaos::next_bundle_step(8, false) == 1);
}

TEST_CASE("a bundle passes when the middle frames sit on the line between its ends") {
  chaos::FrameDetections key{standing(300)}, end{standing(330)};
  std::vector<chaos::FrameDetections> inner{{standing(310)}, {standing(320)}};
  for (auto& f : inner) f[0].has_3d = false;
  REQUIRE(chaos::bundle_ok(key, inner, end, false));
  chaos::fill_bundle(key, inner, end);
  CHECK(inner[0][0].has_3d);
  CHECK(std::abs(inner[0][0].kp3d[0].x - standing(310).kp3d[0].x) < 1e-4f);  // linear in time
}

TEST_CASE("a bundle fails on a sudden move or a change in who is there") {
  chaos::FrameDetections key{standing(300)}, end{standing(330)};
  std::vector<chaos::FrameDetections> jump{{standing(310)}, {standing(320)}};
  jump[1][0].kp[9].y += 40;  // a wrist flicks up 40 px against a 370 px body: 11%
  CHECK_FALSE(chaos::bundle_ok(key, jump, end, false));
  std::vector<chaos::FrameDetections> extra{{standing(310)}, {standing(320), standing(900)}};
  CHECK_FALSE(chaos::bundle_ok(key, extra, end, false));
  std::vector<chaos::FrameDetections> weak{{standing(310)}, {standing(320), standing(900)}};
  weak[1][1].box_score = 0.35f;  // fast mode ignores weak boxes, deep mode counts them
  CHECK(chaos::bundle_ok(key, weak, end, false));
  CHECK_FALSE(chaos::bundle_ok(key, weak, end, true));
}
