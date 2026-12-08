#include "media/video_decoder.h"
#include "pose2d/pose_estimator.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstring>
#include <vector>

namespace {
chaos::PoseModelPaths models() { return {CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX}; }

chaos::VideoFrame demo_frame() {
  auto dec = chaos::VideoDecoder::open(CHAOS_DEMO_IMAGE, {.hardware = false});
  REQUIRE(dec.has_value());
  auto f = (*dec)->next();
  REQUIRE(f.has_value());
  REQUIRE(f->has_value());
  return std::move(**f);
}

std::unique_ptr<chaos::PoseEstimator> cpu_estimator() {
  auto est = chaos::PoseEstimator::create(models(), {.coreml = false});
  REQUIRE(est.has_value());
  return std::move(*est);
}
}  // namespace

TEST_CASE("a JPEG opens as a one-frame video") {
  auto dec = chaos::VideoDecoder::open(CHAOS_DEMO_IMAGE, {.hardware = false});
  REQUIRE(dec.has_value());
  REQUIRE((*dec)->info().width == 218);
  REQUIRE((*dec)->info().height == 346);
  auto first = (*dec)->next();
  REQUIRE(first.has_value());
  REQUIRE(first->has_value());
  REQUIRE((*first)->time_s == 0.0);
  auto end = (*dec)->next();
  REQUIRE(end.has_value());
  REQUIRE_FALSE(end->has_value());
}

TEST_CASE("missing model file names the path") {
  auto est = chaos::PoseEstimator::create({"/no/such/detector.onnx", CHAOS_RTMPOSE_ONNX});
  REQUIRE_FALSE(est.has_value());
  REQUIRE(est.error().code == chaos::Errc::io);
  REQUIRE(est.error().message.find("/no/such/detector.onnx") != std::string::npos);
}

TEST_CASE("demo image: one person, full body inside the box") {
  auto frame = demo_frame();
  auto est = cpu_estimator();
  auto dets = est->detect(frame.view());
  REQUIRE(dets.has_value());
  REQUIRE(dets->size() >= 1);
  const auto& p = (*dets)[0];
  REQUIRE(p.box_score > 0.8f);
  REQUIRE(p.kp[17].y < p.kp[19].y);  // head above hip
  REQUIRE(p.kp[19].y < p.kp[15].y);  // hip above left ankle
  int confident = 0;
  for (const auto& k : p.kp) confident += k.score > 0.3f;
  REQUIRE(confident >= 20);
}

TEST_CASE("CPU detections are bit-identical across runs") {
  auto frame = demo_frame();
  auto est = cpu_estimator();
  auto a = est->detect(frame.view());
  auto b = est->detect(frame.view());
  REQUIRE(a.has_value());
  REQUIRE(b.has_value());
  REQUIRE(a->size() == b->size());
  for (size_t i = 0; i < a->size(); ++i) REQUIRE(std::memcmp(&(*a)[i], &(*b)[i], sizeof(chaos::Pose2D)) == 0);
}

TEST_CASE("CoreML result is close to CPU") {
  auto frame = demo_frame();
  auto cpu = cpu_estimator()->detect(frame.view());
  auto ml = chaos::PoseEstimator::create(models(), {.coreml = true});
  REQUIRE(ml.has_value());
  auto gpu = (*ml)->detect(frame.view());
  REQUIRE(cpu.has_value());
  if (!gpu) FAIL(gpu.error().message);
  REQUIRE(gpu.has_value());
  REQUIRE_FALSE(cpu->empty());
  REQUIRE_FALSE(gpu->empty());
  for (int j = 0; j < chaos::kHalpeCount; ++j) {
    const auto& c = (*cpu)[0].kp[j];
    const auto& g = (*gpu)[0].kp[j];
    if (c.score > 0.5f) REQUIRE(std::hypot(c.x - g.x, c.y - g.y) < 3.0f);
  }
}

TEST_CASE("blank frame gives no detections") {
  std::vector<std::uint8_t> grey(320 * 240 * 3, 128);
  auto dets = cpu_estimator()->detect({grey.data(), 320, 240});
  REQUIRE(dets.has_value());
  REQUIRE(dets->empty());
}

TEST_CASE("CoreML failing at load falls back to CPU") {
  std::vector<bool> calls;
  auto used = chaos::load_with_cpu_fallback(true, [&](bool coreml) {
    calls.push_back(coreml);
    if (coreml) throw std::runtime_error("MLProgram unsupported");
  });
  REQUIRE(used);
  CHECK_FALSE(*used);
  CHECK(calls == std::vector<bool>{true, false});
  auto failed = chaos::load_with_cpu_fallback(false, [](bool) { throw std::runtime_error("bad model"); });
  CHECK_FALSE(failed);
}
