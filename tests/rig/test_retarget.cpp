#include "rig/bone_map.h"
#include "rig/retarget.h"
#include "rig_builders.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace chaos;

namespace {

// A canonical clip: the 1.75 m T-pose with every bone swinging about a bone-specific axis.
Clip canonical_clip(std::size_t frames, bool posed = true) {
  const Skeleton s = anthropometric_skeleton(1.75f);
  Clip c;
  for (int b = 0; b < kBoneCount; ++b) {
    c.bone_names.emplace_back(kBoneNames[static_cast<std::size_t>(b)]);
    c.parents.push_back(kBoneParents[static_cast<std::size_t>(b)]);
    c.offsets.push_back(s.offsets[static_cast<std::size_t>(b)]);
  }
  c.rate_hz = 30;
  for (std::size_t f = 0; f < frames; ++f) {
    const float t = static_cast<float>(f) * 0.37f;
    c.root.push_back(s.offsets[Hips] + Vec3{0.1f * t, 0, 0.2f * t});
    for (int b = 0; b < kBoneCount; ++b) {
      const float k = static_cast<float>(b);
      c.rotations.push_back(posed ? axis_angle(normalize(Vec3{std::sin(k), std::cos(2 * k), 0.5f}), 0.8f * std::sin(t + k)) : Quat{});
      c.confidence.push_back(0.5f);
    }
    c.contacts.push_back(0);
  }
  return c;
}

std::vector<Vec3> joint_positions(const Clip& c, std::size_t f) {
  const std::size_t n = c.parents.size();
  const auto x = object_space(c.parents, c.offsets, c.root[f], std::span(c.rotations).subspan(f * n, n));
  std::vector<Vec3> p;
  for (const Xform& t : x) p.push_back(t.t);
  return p;
}

// For every mapped canonical bone whose canonical child is mapped, the rig bone points the same way.
void check_directions(const Clip& canon, const Clip& rigged, const BoneMap& m) {
  for (std::size_t f = 0; f < canon.frames(); ++f) {
    const auto cp = joint_positions(canon, f), rp = joint_positions(rigged, f);
    for (int b = 1; b < kBoneCount; ++b) {
      const int parent = kBoneParents[static_cast<std::size_t>(b)];
      const int rb = m.rig_bone[static_cast<std::size_t>(b)], rp_ = m.rig_bone[static_cast<std::size_t>(parent)];
      if (rb < 0 || rp_ < 0) continue;
      const Vec3 dc = normalize(cp[static_cast<std::size_t>(b)] - cp[static_cast<std::size_t>(parent)]);
      const Vec3 dr = normalize(rp[static_cast<std::size_t>(rb)] - rp[static_cast<std::size_t>(rp_)]);
      INFO("frame " << f << " bone " << kBoneNames[static_cast<std::size_t>(b)]);
      CHECK(dot(dc, dr) >= 0.9999f);
    }
  }
}

}  // namespace

TEST_CASE("the canonical bind pose puts a T-pose rig in its bind pose", "[retarget]") {
  const Rig rig = test::canonical_rig(test::kMixamo);
  const auto out = retarget(canonical_clip(2, false), rig, map_bones(rig));
  REQUIRE(out.has_value());
  CHECK(out->bone_names == rig.names);
  for (const Quat& q : out->rotations) CHECK(angle_between(q, Quat{}) < 1e-4f);
}

TEST_CASE("an A-pose rig points each mapped bone along the canonical bone", "[retarget]") {
  Rig rig = test::canonical_rig(test::kMixamo);
  rig.bind_r[LeftUpperArm] = axis_angle({0, 0, 1}, -0.7854f);  // arms 45° down
  rig.bind_r[RightUpperArm] = axis_angle({0, 0, 1}, 0.7854f);
  rig.bind_r[LeftUpperLeg] = axis_angle({0, 0, 1}, 0.1f);
  const BoneMap m = map_bones(rig);
  const Clip canon = canonical_clip(12);
  const auto out = retarget(canon, rig, m);
  REQUIRE(out.has_value());
  check_directions(canon, *out, m);
}

TEST_CASE("unmapped bones keep their bind rotation", "[retarget]") {
  Rig rig = test::canonical_rig(test::kMixamo);
  const int twist = test::add_bone(rig, "mixamorig:LeftForeArmTwist", LeftLowerArm, {0.05f, 0, 0});
  rig.bind_r[static_cast<std::size_t>(twist)] = axis_angle({1, 0, 0}, 0.3f);
  const BoneMap m = map_bones(rig);
  const auto out = retarget(canonical_clip(5), rig, m);
  REQUIRE(out.has_value());
  for (std::size_t f = 0; f < 5; ++f)
    CHECK(angle_between(out->rotations[f * rig.names.size() + static_cast<std::size_t>(twist)], rig.bind_r[static_cast<std::size_t>(twist)]) < 1e-5f);
}

TEST_CASE("root translation scales by rig hips height over canonical hips height", "[retarget]") {
  Rig rig = test::canonical_rig(test::kMixamo);
  for (Vec3& t : rig.bind_t) t = t * 2.0f;
  const Clip canon = canonical_clip(4);
  const auto out = retarget(canon, rig, map_bones(rig));
  REQUIRE(out.has_value());
  for (std::size_t f = 0; f < 4; ++f) CHECK(length(out->root[f] - canon.root[f] * 2.0f) < 1e-4f);
}

TEST_CASE("root motion goes through a Root bone above Hips", "[retarget]") {
  Rig rig;
  test::add_bone(rig, "Root", -1, {0, 0, 0});
  const Rig body = test::canonical_rig(test::kMixamo);
  for (std::size_t b = 0; b < body.names.size(); ++b) test::add_bone(rig, body.names[b], body.parents[b] + 1, body.bind_t[b]);
  const Clip canon = canonical_clip(4);
  const BoneMap m = map_bones(rig);
  const auto out = retarget(canon, rig, m);
  REQUIRE(out.has_value());
  for (std::size_t f = 0; f < 4; ++f) CHECK(length(joint_positions(*out, f)[1] - canon.root[f]) < 1e-4f);
}

TEST_CASE("a canonical bone count other than 22 is rejected", "[retarget]") {
  Clip c = canonical_clip(2);
  c.bone_names.pop_back();
  const Rig rig = test::canonical_rig(test::kMixamo);
  CHECK_FALSE(retarget(c, rig, map_bones(rig)).has_value());
}
