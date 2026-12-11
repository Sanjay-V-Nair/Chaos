#include "solve/contacts.h"
#include "solve/kinematics.h"
#include "synthetic_motion.h"

#include <catch2/catch_test_macros.hpp>

#include <random>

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

bool planted(const Contacts& c, size_t f, Foot foot) { return (c[f] >> static_cast<int>(foot)) & 1; }

}  // namespace

TEST_CASE("standing feet are planted every frame") {
  const auto c = detect_contacts(from_truth(make_motion(Motion::stand, 1, kH, 0, 1)), kH, {});
  REQUIRE(c.size() == 30);
  for (auto bits : c) CHECK(bits == 3);
}

TEST_CASE("walk in place alternates contacts") {
  const auto s = make_motion(Motion::walk_in_place, 3, kH, 0, 1);
  const auto c = detect_contacts(from_truth(s), kH, {});
  int left_only = 0, right_only = 0;
  for (size_t f = 0; f < c.size(); ++f) {
    CHECK(c[f] != 0);  // one foot always supports
    left_only += c[f] == 1;
    right_only += c[f] == 2;
    for (Foot foot : {Foot::left, Foot::right}) {
      const float ankle = s.joints[f][foot == Foot::left ? LeftFoot : RightFoot].y - kAnkleHeightFraction * kH;
      if (ankle > 0.08f) CHECK_FALSE(planted(c, f, foot));
    }
  }
  CHECK(left_only > 5);
  CHECK(right_only > 5);
}

TEST_CASE("both feet airborne gives no contact") {
  const auto s = make_motion(Motion::jump, 1.5, kH, 0, 1);
  const auto c = detect_contacts(from_truth(s), kH, {});
  for (size_t f = 0; f < c.size(); ++f)
    if (s.root[f].y - s.root[0].y > 0.10f) CHECK(c[f] == 0);
}

TEST_CASE("hysteresis and minimum duration stop flicker") {
  auto a = from_truth(make_motion(Motion::stand, 2, kH, 0, 1));
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> noise(-0.01f, 0.01f);
  for (auto& r : a.root) r.y += 0.04f + noise(rng);
  const auto c = detect_contacts(a, kH, {});
  size_t first = c.size(), last = 0;
  int runs = 0;
  for (size_t f = 0; f < c.size(); ++f) {
    if (planted(c, f, Foot::left)) {
      if (f == 0 || !planted(c, f - 1, Foot::left)) ++runs;
      first = std::min(first, f);
      last = f;
    }
  }
  CHECK(runs == 1);
  CHECK(last == c.size() - 1);
  CHECK(first <= 5);
}

TEST_CASE("an override forces a range planted or free") {
  const auto a = from_truth(make_motion(Motion::stand, 1, kH, 0, 1));
  const ContactOverride o[] = {{Foot::left, 5, 9, false}, {Foot::left, 7, 7, true}};
  const auto c = detect_contacts(a, kH, o);
  for (size_t f = 0; f < c.size(); ++f) {
    CHECK(planted(c, f, Foot::right));
    CHECK(planted(c, f, Foot::left) == (f < 5 || f > 9 || f == 7));
  }
}

TEST_CASE("an inverted shot gives no contacts") {
  // Shot 1 (frames 0-29) stands; shot 2 (30-59) is the same pose turned upside down about its hips.
  auto a = from_truth(make_motion(Motion::stand, 2, kH, 0, 1));
  const Quat flip = axis_angle({0, 0, 1}, 3.14159265f);
  for (size_t f = 30; f < a.local.size(); ++f) {
    a.local[f][Hips] = flip * a.local[f][Hips];
    a.root[f].y = 1.0f;
  }
  a.cuts = {30};
  const auto c = detect_contacts(a, kH, {});
  CHECK(planted(c, 10, Foot::left));
  for (size_t f = 30; f < c.size(); ++f) CHECK(c[f] == 0);
}

TEST_CASE("each shot finds its own floor") {
  // Shot 2 stands 0.5 m higher (another camera, another floor estimate): its feet still plant.
  auto a = from_truth(make_motion(Motion::stand, 2, kH, 0, 1));
  for (size_t f = 30; f < a.root.size(); ++f) a.root[f].y += 0.5f;
  a.cuts = {30};
  const auto c = detect_contacts(a, kH, {});
  CHECK(planted(c, 45, Foot::left));
  CHECK(planted(c, 45, Foot::right));
}
