#include "app/orbit_camera.h"
#include "app/skeleton_renderer.h"
#include "pose2d/pose_types.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <vector>

using namespace chaos;

namespace {

std::array<float, 4> project(const Mat4& m, Vec3 p) {
  std::array<float, 4> r{};
  for (int row = 0; row < 4; ++row)
    r[row] = m[0 * 4 + row] * p.x + m[1 * 4 + row] * p.y + m[2 * 4 + row] * p.z + m[3 * 4 + row];
  return r;
}

}  // namespace

TEST_CASE("camera target projects to the screen centre") {
  OrbitCamera cam;
  cam.yaw = 0.7f;
  auto c = project(cam.view_proj(16.f / 9.f), cam.target);
  REQUIRE(c[3] > 0);
  CHECK(c[0] / c[3] == Catch::Approx(0).margin(1e-5));
  CHECK(c[1] / c[3] == Catch::Approx(0).margin(1e-5));
  CHECK(c[2] / c[3] > 0);
  CHECK(c[2] / c[3] < 1);
}

TEST_CASE("a point above the target is in the top half") {
  OrbitCamera cam;
  auto c = project(cam.view_proj(1.f), {cam.target.x, cam.target.y + 0.5f, cam.target.z});
  CHECK(c[1] / c[3] < 0);  // Vulkan clip space: y points down
}

TEST_CASE("orbit clamps pitch and zoom clamps distance") {
  OrbitCamera cam;
  cam.orbit(0.f, 10.f);
  CHECK(cam.pitch == Catch::Approx(1.5f));
  cam.orbit(0.f, -10.f);
  CHECK(cam.pitch == Catch::Approx(-1.5f));
  cam.zoom(1000.f);
  CHECK(cam.distance == Catch::Approx(50.f));
  cam.zoom(1e-6f);
  CHECK(cam.distance == Catch::Approx(0.5f));
}

TEST_CASE("skeleton_lines makes two vertices per non-root bone plus the grid") {
  std::vector<Vec3> joints(kHalpeCount, Vec3{0, 1, 0});
  std::vector<float> conf(kHalpeCount, 1.f);
  auto v = skeleton_lines(joints, conf, kHalpeParents);
  CHECK(v.size() == 50 + 44);
}

TEST_CASE("confidence picks the line colour") {
  std::vector<Vec3> joints(kHalpeCount, Vec3{0, 1, 0});
  std::vector<float> conf(kHalpeCount, 0.9f);
  conf[1] = 0.2f;  // left eye: amber
  conf[2] = 0.f;   // right eye: red
  auto v = skeleton_lines(joints, conf, kHalpeParents);
  // Bones come first, in joint order, root skipped: joint 0 is nose (parent 18), then 1, 2.
  CHECK(v[0].rgba == kLineGreen);
  CHECK(v[2].rgba == kLineAmber);
  CHECK(v[4].rgba == kLineRed);
}
