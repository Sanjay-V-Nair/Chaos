#include "body3d/body_estimator.h"
#include "media/video_decoder.h"
#include "pose2d/pose_estimator.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstring>

namespace {

chaos::VideoFrame demo_frame() {
  auto dec = chaos::VideoDecoder::open(CHAOS_DEMO_IMAGE, {.hardware = false});
  REQUIRE(dec.has_value());
  auto f = (*dec)->next();
  REQUIRE(f.has_value());
  REQUIRE(f->has_value());
  return std::move(**f);
}

chaos::Pose2D demo_person(const chaos::VideoFrame& frame) {
  auto est = chaos::PoseEstimator::create({CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX}, {.coreml = false});
  REQUIRE(est.has_value());
  auto dets = (*est)->detect(frame.view());
  REQUIRE(dets.has_value());
  REQUIRE_FALSE(dets->empty());
  return (*dets)[0];
}

chaos::BodyEstimator& body() {
  static auto est = chaos::BodyEstimator::create(CHAOS_SAM3DB_DIR);
  REQUIRE(est.has_value());
  return **est;
}

float dist(const chaos::Vec3& a, const chaos::Vec3& b) {
  return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

}  // namespace

TEST_CASE("missing model dir is an io error") {
  auto est = chaos::BodyEstimator::create("/no/such/sam3db");
  REQUIRE_FALSE(est.has_value());
  CHECK(est.error().code == chaos::Errc::io);
}

TEST_CASE("SAM 3D Body keypoints project onto the RTMPose joints of the demo skier") {
  const auto frame = demo_frame();
  const auto person = demo_person(frame);
  auto b = body().estimate(frame.view(), person.box);
  REQUIRE(b.has_value());
  const float box_h = person.box[3] - person.box[1];
  // MHR-70 index → Halpe-26 index: nose, shoulders, elbows, wrists, knees, ankles.
  const std::pair<int, int> pairs[] = {{0, 0},   {5, 5},   {6, 6},   {7, 7},   {8, 8},   {62, 9},
                                       {41, 10}, {11, 13}, {12, 14}, {13, 15}, {14, 16}};
  float sum = 0;
  for (auto [m, h] : pairs) {
    const auto& k = b->kp[m];
    REQUIRE(k.z > 0.1f);
    const float u = k.x / k.z * b->focal_px + frame.width * 0.5f;
    const float v = k.y / k.z * b->focal_px + frame.height * 0.5f;
    INFO("mhr " << m << " -> (" << u << ", " << v << "), rtmpose (" << person.kp[h].x << ", " << person.kp[h].y << ")");
    const float err = std::hypot(u - person.kp[h].x, v - person.kp[h].y);
    CHECK(err < 0.06f * box_h);  // two different models: joint definitions differ by a few percent
    sum += err;
  }
  CHECK(sum / std::size(pairs) < 0.04f * box_h);
  const float thigh = dist(b->kp[9], b->kp[11]);
  CHECK(thigh > 0.30f);
  CHECK(thigh < 0.55f);
}

TEST_CASE("SAM 3D Body on CPU is bit-identical across runs") {
  const auto frame = demo_frame();
  const auto person = demo_person(frame);
  auto a = body().estimate(frame.view(), person.box);
  auto c = body().estimate(frame.view(), person.box);
  REQUIRE(a.has_value());
  REQUIRE(c.has_value());
  CHECK(std::memcmp(&*a, &*c, sizeof(chaos::Body3D)) == 0);
}
