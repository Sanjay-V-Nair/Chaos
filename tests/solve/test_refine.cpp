#include "solve/refine.h"
#include "solve/contacts.h"
#include "solve/foot_lock.h"
#include "solve/kinematics.h"
#include "synthetic_motion.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <random>

using namespace chaos;

namespace {

constexpr Camera kCam{1500, 640, 480};
constexpr float kDeg = std::numbers::pi_v<float> / 180;

struct Case {
  BodyAnim truth, start;
  Contacts contacts;
  std::vector<FrameView> views;
};

// A known walk, its joints turned by smooth sines, and what a noisy detector with outliers sees of the known walk.
Case disturbed_walk(double seconds) {
  const auto m = test::make_motion(test::Motion::walk_in_place, seconds, 1.75f, 0, 1);
  Case c;
  c.truth.skel = m.skel;
  c.truth.root = m.root;
  c.truth.local = m.local;
  c.truth.confidence.resize(m.local.size());
  for (auto& f : c.truth.confidence) f.fill(1);
  c.contacts = detect_contacts(c.truth, 1.75f, {});
  std::mt19937 rng(7);
  std::normal_distribution<float> gauss;
  std::uniform_real_distribution<float> uniform(0, 1);
  for (size_t f = 0; f < m.local.size(); ++f) {
    FrameView v;
    v.box_side = 600;
    for (size_t i = 0; i < kScoredBones.size(); ++i) {
      const auto px = project(kCam, m.joints[f][kScoredBones[i]], {0.1f, 0.9f, 4});
      const float sigma = (uniform(rng) < 0.03f ? 0.10f : 0.01f) * v.box_side;
      v.joints[i] = {static_cast<float>(px[0]) + sigma * gauss(rng), static_cast<float>(px[1]) + sigma * gauss(rng), 0.9f, {}};
    }
    c.views.push_back(v);
  }
  c.start = c.truth;
  for (int b = 0; b < kBoneCount; ++b) {
    if (kJointLimits[b].swing_deg == 0) continue;
    for (int turn = 0; turn < 3; ++turn) {
      const Vec3 axis = normalize(Vec3{gauss(rng), gauss(rng), gauss(rng)});
      const float hz = 0.2f + 0.8f * uniform(rng), phase = 6.2832f * uniform(rng);
      for (size_t f = 0; f < c.start.local.size(); ++f)
        c.start.local[f][b] = normalize(c.start.local[f][b] * axis_angle(axis, 5 * kDeg * std::sin(6.2832f * hz * static_cast<float>(f) / 30 + phase)));
    }
  }
  c.start = lock_feet(c.start, c.contacts, 1.75f);
  return c;
}

// Mean limb joint distance, seen from the hips, metres.
float limb_error(const BodyAnim& a, const BodyAnim& b) {
  float sum = 0;
  for (size_t f = 0; f < a.local.size(); ++f) {
    const auto p = forward_kinematics(a.skel, a.root[f], a.local[f]), q = forward_kinematics(b.skel, b.root[f], b.local[f]);
    for (int j : kScoredBones) sum += length((p[j] - p[Hips]) - (q[j] - q[Hips]));
  }
  return sum / static_cast<float>(a.local.size() * kScoredBones.size());
}

FrameRange whole(const Case& c) { return {0, c.start.local.size() - 1}; }

}  // namespace

TEST_CASE("refine recovers a disturbed walk") {
  const Case c = disturbed_walk(2);
  const auto r = refine_shot(c.start, c.contacts, kCam, c.views, whole(c));
  REQUIRE(r);
  REQUIRE(r->local.size() == c.start.local.size());
  const float before = limb_error(c.truth, c.start), after = limb_error(c.truth, *r);
  INFO("before " << before << " after " << after);
  CHECK(after < 0.6f * before);
}

TEST_CASE("refine gives the same bits twice") {
  const Case c = disturbed_walk(0.7);
  const auto a = refine_shot(c.start, c.contacts, kCam, c.views, whole(c));
  const auto b = refine_shot(c.start, c.contacts, kCam, c.views, whole(c));
  REQUIRE(a);
  REQUIRE(b);
  CHECK(a->local == b->local);
  CHECK(a->root == b->root);
  CHECK_FALSE(a->local == c.start.local);
}

TEST_CASE("refine stops when cancelled") {
  const Case c = disturbed_walk(0.5);
  const std::atomic<bool> cancel{true};
  const auto r = refine_shot(c.start, c.contacts, kCam, c.views, whole(c), {&cancel});
  REQUIRE_FALSE(r);
  CHECK(r.error().code == Errc::cancelled);
}

TEST_CASE("refine reports progress inside its share") {
  const Case c = disturbed_walk(0.5);
  std::atomic<float> fraction{0};
  REQUIRE(refine_shot(c.start, c.contacts, kCam, c.views, whole(c), {nullptr, &fraction, 0.25f, 0.5f}));
  CHECK(fraction == 0.5f);
}

TEST_CASE("refine survives unseen joints and frames") {
  Case c = disturbed_walk(0.7);
  for (size_t f = 0; f < 8; ++f) c.views[f] = FrameView{};       // enters late
  for (size_t f = 12; f < 16; ++f) c.views[f] = FrameView{};     // hidden for a moment
  for (auto& v : c.views) v.joints[2].score = v.joints[5].score = 0;  // hands never seen
  const auto r = refine_shot(c.start, c.contacts, kCam, c.views, whole(c));
  REQUIRE(r);
  for (size_t f = 0; f < r->local.size(); ++f) {
    CHECK(std::isfinite(length(r->root[f])));
    CHECK(angle_between(r->local[f][LeftHand], c.start.local[f][LeftHand]) < 0.1f * kDeg);
    for (const Quat& q : r->local[f]) CHECK(std::fabs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1) < 1e-3f);
  }
  for (auto& v : c.views) v = FrameView{};
  const auto none = refine_shot(c.start, c.contacts, kCam, c.views, whole(c));
  REQUIRE_FALSE(none);
  CHECK(none.error().code == Errc::invalid_argument);
}

TEST_CASE("refine changes only the shot asked for") {
  const Case c = disturbed_walk(1);
  const auto r = refine_shot(c.start, c.contacts, kCam, c.views, {10, 24});
  REQUIRE(r);
  CHECK(r->local.size() == 15);
  CHECK(r->root.size() == 15);
}

TEST_CASE("refine_pieces cover a long shot") {
  for (size_t n : {1u, 299u, 300u}) CHECK(refine_pieces({5, 5 + n - 1}).size() == 1);
  for (size_t n : {301u, 570u, 571u, 700u, 2000u}) {
    const auto p = refine_pieces({5, 5 + n - 1});
    REQUIRE(p.size() > 1);
    CHECK(p.front().first == 5);
    CHECK(p.back().last == 5 + n - 1);
    for (size_t i = 0; i < p.size(); ++i) {
      CHECK(p[i].size() <= kPieceFrames);
      CHECK(p[i].size() > kPieceOverlap);
      if (i) CHECK(p[i - 1].last + 1 - p[i].first == kPieceOverlap);
    }
  }
}

TEST_CASE("refine joins the pieces of a long shot without a jump") {
  Case c = disturbed_walk(310.0 / 30);
  for (size_t f = 0; f < c.views.size(); ++f)
    if (f % 4) c.views[f] = FrameView{};  // fewer points: the pieces are under test, not the match
  REQUIRE(refine_pieces(whole(c)).size() == 2);
  const auto r = refine_shot(c.start, c.contacts, kCam, c.views, whole(c));
  REQUIRE(r);
  REQUIRE(r->local.size() == c.start.local.size());
  REQUIRE(r->root.size() == c.start.root.size());
  REQUIRE(r->confidence.size() == c.start.local.size());
  const auto change = [&](size_t f, int b) { return conjugate(c.start.local[f][b]) * r->local[f][b]; };
  float worst = 0, root = 0;
  for (size_t f = 1; f < r->local.size(); ++f) {
    root = std::max(root, length((r->root[f] - c.start.root[f]) - (r->root[f - 1] - c.start.root[f - 1])));
    for (int b : kScoredBones) worst = std::max(worst, angle_between(change(f, b), change(f - 1, b)) / kDeg);
  }
  INFO("largest step of the change: " << worst << " deg, " << root << " m");
  CHECK(worst < 6);
  CHECK(root < 0.03f);
}
