#include "../media/synth_video.h"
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
  return p;
}
}  // namespace

TEST_CASE("analyze synthetic clip: every frame, no people") {
  auto clip = synth_clip(10);
  auto est = cpu_estimator();
  chaos::Progress progress;
  auto cache = chaos::analyze_video(clip, "0123456789abcdef", *est, progress);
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

TEST_CASE("cancel stops within one frame and returns cancelled") {
  auto clip = synth_clip(10);
  auto est = cpu_estimator();
  chaos::Progress progress;
  progress.cancel = true;
  auto cache = chaos::analyze_video(clip, "0123456789abcdef", *est, progress);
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
  REQUIRE(clip->joint_names.size() == 26);
  REQUIRE(clip->joint_names[19] == "hip");
  REQUIRE(clip->parents[19] == -1);
  REQUIRE(clip->meta.find("source_hash=0123456789abcdef\n") != std::string::npos);
}

TEST_CASE("bake is deterministic") {
  chaos::DetectionCache cache{"0123456789abcdef", {0.0, 0.1, 0.2}, {{standing(300)}, {}, {standing(310)}}};
  chaos::SessionModel s;
  s.subject_height_m = 1.6f;
  auto a = chaos::encode_clip_v0(chaos::bake_clip(cache, s).value()).value();
  auto b = chaos::encode_clip_v0(chaos::bake_clip(cache, s).value()).value();
  REQUIRE(a == b);
}
