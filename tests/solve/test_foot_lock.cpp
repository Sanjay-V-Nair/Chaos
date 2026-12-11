#include "solve/foot_lock.h"
#include "solve/contacts.h"
#include "solve/kinematics.h"
#include "synthetic_motion.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace chaos;
using namespace chaos::test;

namespace {

constexpr float kH = 1.75f;

BodyAnim from_truth(const Synthetic& s) {
  BodyAnim a;
  a.skel = s.skel;
  a.root = s.root;
  a.local = s.local;
  a.confidence.assign(s.local.size(), {});
  return a;
}

Vec3 ankle(const BodyAnim& a, size_t f, Bone b) { return forward_kinematics(a.skel, a.root[f], a.local[f])[b]; }

// Distance from frame f to the nearest planted frame of this foot (large when none).
int distance_to_run(const Contacts& c, size_t f, int bit) {
  int best = 1 << 20;
  for (size_t g = 0; g < c.size(); ++g)
    if ((c[g] >> bit) & 1) best = std::min(best, static_cast<int>(f > g ? f - g : g - f));
  return best;
}

}  // namespace

TEST_CASE("a sliding planted foot is held in place") {
  auto a = from_truth(make_motion(Motion::stand, 2, kH, 0, 1));
  for (size_t f = 0; f < a.root.size(); ++f) a.root[f].x += 0.05f * static_cast<float>(f) / 30;
  const Contacts c(a.root.size(), 3);
  CHECK(foot_skate_m(a, c) > 0.09f);
  CHECK(foot_skate_m(lock_feet(a, c, kH), c) < 0.005f);
}

TEST_CASE("lock blends in without a pop") {
  auto a = from_truth(make_motion(Motion::walk_in_place, 3, kH, 0, 1));
  for (size_t f = 0; f < a.root.size(); ++f) a.root[f].x += 0.05f * static_cast<float>(f) / 30;
  const auto c = detect_contacts(a, kH, {});
  const auto locked = lock_feet(a, c, kH);
  // No pop: the locked ankle never moves more than 1 cm per frame faster than the tracked ankle.
  for (Bone b : {LeftFoot, RightFoot})
    for (size_t f = 1; f < locked.root.size(); ++f)
      CHECK(length(ankle(locked, f, b) - ankle(locked, f - 1, b)) < length(ankle(a, f, b) - ankle(a, f - 1, b)) + 0.01f);
}

TEST_CASE("free frames are untouched") {
  const auto a = from_truth(make_motion(Motion::walk_in_place, 3, kH, 0, 1));
  const auto c = detect_contacts(a, kH, {});
  const auto locked = lock_feet(a, c, kH);
  int checked = 0;
  for (size_t f = 0; f < a.local.size(); ++f)
    for (int bit : {0, 1}) {
      if (distance_to_run(c, f, bit) <= kLockBlendFrames) continue;
      ++checked;
      for (Bone b : bit == 0 ? std::array{LeftUpperLeg, LeftLowerLeg, LeftFoot} : std::array{RightUpperLeg, RightLowerLeg, RightFoot}) {
        CHECK(locked.local[f][b].w == a.local[f][b].w);
        CHECK(locked.local[f][b].x == a.local[f][b].x);
      }
    }
  CHECK(checked > 0);
}

TEST_CASE("feet stand on the floor after locking") {
  auto a = from_truth(make_motion(Motion::stand, 1, kH, 0, 1));
  for (auto& r : a.root) r.y += 0.03f;
  const Contacts c(a.root.size(), 3);
  const auto locked = lock_feet(a, c, kH);
  for (size_t f = 0; f < locked.root.size(); ++f)
    for (Bone b : {LeftFoot, RightFoot})
      CHECK(ankle(locked, f, b).y == Catch::Approx(kAnkleHeightFraction * kH).margin(0.005));
}

TEST_CASE("final: foot lock does not reach across a cut") {
  // Shot A (0-29) stands planted at x = 1.5; shot B (30-59) stands free at the origin.
  auto a = from_truth(make_motion(Motion::stand, 2, kH, 0, 1));
  for (size_t f = 0; f < 30; ++f) a.root[f].x += 1.5f;
  a.cuts = {30};
  Contacts c(a.local.size(), 0);
  for (size_t f = 0; f < 30; ++f) c[f] = 3;
  const BodyAnim out = lock_feet(a, c, kH);
  for (size_t f = 30; f < 34; ++f) CHECK(length(ankle(out, f, LeftFoot) - ankle(a, f, LeftFoot)) < 1e-4f);
}

TEST_CASE("final: root pinning restarts at a cut") {
  // Planted in both shots: the root jump at the cut is not integrated into shot B.
  auto a = from_truth(make_motion(Motion::stand, 2, kH, 0, 1));
  for (size_t f = 0; f < 30; ++f) a.root[f].x += 1.5f;
  a.cuts = {30};
  const Contacts c(a.local.size(), 3);
  const BodyAnim out = lock_feet(a, c, kH);
  CHECK(out.root[45].x == Catch::Approx(a.root[45].x).margin(1e-4));
}
