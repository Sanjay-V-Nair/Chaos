#include "bvh.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace chaos;

namespace {
constexpr const char* kTwoJoints = R"(HIERARCHY
ROOT Hips
{
  OFFSET 0.0 0.0 0.0
  CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation
  JOINT Chest
  {
    OFFSET 0.0 10.0 2.0
    CHANNELS 3 Zrotation Xrotation Yrotation
    End Site
    {
      OFFSET 0.0 5.0 0.0
    }
  }
}
MOTION
Frames: 3
Frame Time: 0.008333333
0 90 0 0 0 0 0 0 0
1 91 2 10 20 30 -5 15 40
2 92 4 0 0 0 0 0 0
)";

float qdist(Quat a, Quat b) { return angle_between(a, b); }
Quat deg(Vec3 axis, float d) { return axis_angle(axis, d * 3.14159265f / 180); }
}  // namespace

TEST_CASE("a two-joint BVH loads with offsets, channels and frames", "[bvh]") {
  const auto c = parse_bvh(kTwoJoints, 0.01f);
  REQUIRE(c.has_value());
  CHECK(c->bone_names == std::vector<std::string>{"Hips", "Chest"});
  CHECK(c->parents == std::vector<std::int16_t>{-1, 0});
  CHECK(std::fabs(c->offsets[1].y - 0.1f) < 1e-7f);
  CHECK(std::fabs(c->offsets[1].z - 0.02f) < 1e-7f);
  REQUIRE(c->frames() == 3);
  CHECK(std::fabs(c->rate_hz - 120.0) < 1e-3);
  CHECK(std::fabs(c->root[1].x - 0.01f) < 1e-7f);
  CHECK(std::fabs(c->root[1].y - 0.91f) < 1e-6f);
  const Quat hips = deg({0, 0, 1}, 10) * deg({1, 0, 0}, 20) * deg({0, 1, 0}, 30);
  const Quat chest = deg({0, 0, 1}, -5) * deg({1, 0, 0}, 15) * deg({0, 1, 0}, 40);
  CHECK(qdist(c->rotations[2], hips) < 1e-6f);
  CHECK(qdist(c->rotations[3], chest) < 1e-6f);
  CHECK(c->confidence.size() == 6);
  CHECK(c->contacts.size() == 3);
}

TEST_CASE("a BVH with too few motion values is rejected", "[bvh]") {
  std::string text = kTwoJoints;
  text.resize(text.size() - 8);
  CHECK_FALSE(parse_bvh(text, 0.01f).has_value());
}
