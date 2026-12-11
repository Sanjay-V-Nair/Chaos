#include "core/math.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

using namespace chaos;
using Catch::Approx;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

void check_vec(Vec3 a, Vec3 b, float eps = 1e-5f) {
  CHECK(a.x == Approx(b.x).margin(eps));
  CHECK(a.y == Approx(b.y).margin(eps));
  CHECK(a.z == Approx(b.z).margin(eps));
}

}  // namespace

TEST_CASE("rotate by axis_angle quarter turn about Y sends Z to X") {
  check_vec(rotate(axis_angle({0, 1, 0}, kPi / 2), {0, 0, 1}), {1, 0, 0});
}

TEST_CASE("from_to maps a onto b, including opposite vectors") {
  const Vec3 pairs[][2] = {{{1, 0, 0}, {0, 1, 0}},
                           {{0.3f, -0.2f, 0.9f}, {-0.5f, 0.4f, 0.1f}},
                           {{0, 1, 0}, {0, -1, 0}},
                           {{1, 0, 0}, {-1, 0, 0}},
                           {{0, 0, 1}, {0, 0, 1}}};
  for (const auto& p : pairs) check_vec(rotate(from_to(p[0], p[1]), normalize(p[0])), normalize(p[1]));
}

TEST_CASE("swing_twist recombines and twist is about the axis") {
  const Quat q = normalize(axis_angle({1, 0, 0}, 0.7f) * axis_angle({0, 1, 0}, 1.1f));
  const Vec3 axis{0, 1, 0};
  const SwingTwist st = swing_twist(q, axis);
  CHECK(angle_between(st.swing * st.twist, q) < 1e-4f);
  check_vec(rotate(st.twist, axis), axis);
  // Swing has no component about the axis: its vector part is perpendicular to it.
  CHECK(st.swing.x * axis.x + st.swing.y * axis.y + st.swing.z * axis.z == Approx(0).margin(1e-5));
}

TEST_CASE("angle_between treats q and -q as equal") {
  const Quat q = axis_angle({0, 0, 1}, 0.4f);
  CHECK(angle_between(q, Quat{-q.w, -q.x, -q.y, -q.z}) == Approx(0).margin(1e-3));
  CHECK(angle_between(Quat{}, axis_angle({0, 1, 0}, kPi / 2)) == Approx(kPi / 2).margin(1e-5));
}

TEST_CASE("look_rotation maps bind aim and side onto targets") {
  const Vec3 aim = normalize(Vec3{0.2f, 0.9f, -0.3f});
  const Vec3 side = normalize(cross(aim, Vec3{0.1f, 0.2f, 1.0f}));
  const Quat r = look_rotation(aim, side, {0, 1, 0}, {1, 0, 0});
  check_vec(rotate(r, {0, 1, 0}), aim);
  check_vec(rotate(r, {1, 0, 0}), side);
}
