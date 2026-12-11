#include "codec/error_metric.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace chaos;

namespace {
// Three bones in a chain, each 0.5 m along x from its parent, one frame at the bind pose.
Clip chain() {
  Clip c;
  c.bone_names = {"a", "b", "c"};
  c.parents = {-1, 0, 1};
  c.offsets = {{0, 0, 0}, {0.5f, 0, 0}, {0.5f, 0, 0}};
  c.root = {{0, 0, 0}};
  c.rotations = {Quat{}, Quat{}, Quat{}};
  c.confidence = {1, 1, 1};
  c.contacts = {0};
  return c;
}
}  // namespace

TEST_CASE("identical poses give zero error", "[error_metric]") {
  const Clip c = chain();
  std::vector<float> err(3, -1);
  bone_errors(c, c.root, c.rotations, 0, 1, 0.03f, err);
  for (float e : err) CHECK(e == 0);
}

TEST_CASE("a root turn moves a leaf by its chord", "[error_metric]") {
  const Clip c = chain();
  std::vector<Quat> lossy = c.rotations;
  lossy[0] = axis_angle({0, 0, 1}, 0.001f);
  std::vector<float> err(3);
  bone_errors(c, c.root, lossy, 0, 1, 0.03f, err);
  CHECK(std::fabs(err[2] - 2 * std::sin(0.0005f) * (1.0f + 0.03f)) < 1e-6f);
  CHECK(err[1] < err[2]);
}

TEST_CASE("root translation error passes to every bone", "[error_metric]") {
  const Clip c = chain();
  const std::vector<Vec3> moved{{0, 0.002f, 0}};
  std::vector<float> err(3);
  bone_errors(c, moved, c.rotations, 0, 1, 0.03f, err);
  for (float e : err) CHECK(std::fabs(e - 0.002f) < 1e-7f);
}

TEST_CASE("reach is shell plus the longest chain below", "[error_metric]") {
  const std::vector<std::int16_t> parents{-1, 0, 1, 0};
  const std::vector<Vec3> offsets{{0, 1, 0}, {0.5f, 0, 0}, {0.5f, 0, 0}, {0, 0.25f, 0}};
  const auto reach = bone_reach(parents, offsets, 0.03f);
  CHECK(std::fabs(reach[0] - 1.03f) < 1e-6f);
  CHECK(std::fabs(reach[1] - 0.53f) < 1e-6f);
  CHECK(std::fabs(reach[2] - 0.03f) < 1e-6f);
  CHECK(std::fabs(reach[3] - 0.03f) < 1e-6f);
}

TEST_CASE("a second root keeps its bind offset", "[error_metric]") {
  const auto x = object_space(std::vector<std::int16_t>{-1, -1}, std::vector<Vec3>{{9, 9, 9}, {1, 2, 3}}, {4, 5, 6},
                              std::vector<Quat>{Quat{}, Quat{}});
  CHECK(x[0].t.x == 4);
  CHECK(x[1].t.z == 3);
}
