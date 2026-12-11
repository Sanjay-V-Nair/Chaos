#include "core/math.h"

#include <algorithm>
#include <cmath>

namespace chaos {

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 v, float s) { return {v.x * s, v.y * s, v.z * s}; }
float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
float length(Vec3 v) { return std::sqrt(dot(v, v)); }
Vec3 normalize(Vec3 v) {
  const float n = length(v);
  return n > 0 ? v * (1.0f / n) : Vec3{0, 0, 0};
}

Quat operator*(Quat a, Quat b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
Quat conjugate(Quat q) { return {q.w, -q.x, -q.y, -q.z}; }
Quat normalize(Quat q) {
  const float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  return n > 0 ? Quat{q.w / n, q.x / n, q.y / n, q.z / n} : Quat{};
}

Vec3 rotate(Quat q, Vec3 v) {
  const Vec3 u{q.x, q.y, q.z};
  const Vec3 t = cross(u, v) * 2.0f;
  return v + t * q.w + cross(u, t);
}

Quat axis_angle(Vec3 axis, float radians) {
  const Vec3 a = normalize(axis);
  const float s = std::sin(radians / 2);
  return {std::cos(radians / 2), a.x * s, a.y * s, a.z * s};
}

Quat from_to(Vec3 from, Vec3 to) {
  const Vec3 a = normalize(from), b = normalize(to);
  const double d = dot(a, b);
  if (d < -1 + 1e-6) {
    Vec3 axis = cross({1, 0, 0}, a);
    if (length(axis) < 1e-3f) axis = cross({0, 1, 0}, a);
    return axis_angle(axis, 3.14159265358979f);
  }
  const Vec3 c = cross(a, b);
  return normalize(Quat{static_cast<float>(1 + d), c.x, c.y, c.z});
}

float angle_between(Quat a, Quat b) {
  // Relative rotation conj(a)·b in doubles; atan2 stays accurate near 0, where acos loses ~1e-3 rad in float.
  const double w = double(a.w) * b.w + double(a.x) * b.x + double(a.y) * b.y + double(a.z) * b.z;
  const double x = double(a.w) * b.x - double(a.x) * b.w - double(a.y) * b.z + double(a.z) * b.y;
  const double y = double(a.w) * b.y + double(a.x) * b.z - double(a.y) * b.w - double(a.z) * b.x;
  const double z = double(a.w) * b.z - double(a.x) * b.y + double(a.y) * b.x - double(a.z) * b.w;
  return static_cast<float>(2 * std::atan2(std::sqrt(x * x + y * y + z * z), std::fabs(w)));
}

SwingTwist swing_twist(Quat q, Vec3 twist_axis) {
  const Vec3 axis = normalize(twist_axis);
  const float p = dot({q.x, q.y, q.z}, axis);
  Quat twist{q.w, axis.x * p, axis.y * p, axis.z * p};
  const double n = std::sqrt(double(twist.w) * twist.w + double(p) * p);
  twist = n < 1e-9 ? Quat{} : normalize(twist);  // a pure 180° swing has no defined twist
  return {q * conjugate(twist), twist};
}

namespace {

// Rotation matrix columns → quaternion (Shepperd's method).
Quat from_basis(Vec3 c0, Vec3 c1, Vec3 c2) {
  const float m00 = c0.x, m10 = c0.y, m20 = c0.z, m01 = c1.x, m11 = c1.y, m21 = c1.z, m02 = c2.x, m12 = c2.y,
              m22 = c2.z;
  const float tr = m00 + m11 + m22;
  Quat q;
  if (tr > 0) {
    const float s = std::sqrt(tr + 1) * 2;
    q = {s / 4, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
  } else if (m00 > m11 && m00 > m22) {
    const float s = std::sqrt(1 + m00 - m11 - m22) * 2;
    q = {(m21 - m12) / s, s / 4, (m01 + m10) / s, (m02 + m20) / s};
  } else if (m11 > m22) {
    const float s = std::sqrt(1 + m11 - m00 - m22) * 2;
    q = {(m02 - m20) / s, (m01 + m10) / s, s / 4, (m12 + m21) / s};
  } else {
    const float s = std::sqrt(1 + m22 - m00 - m11) * 2;
    q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, s / 4};
  }
  return normalize(q);
}

struct Frame {
  Vec3 aim, side, third;
};

Frame orthonormal(Vec3 aim, Vec3 side) {
  const Vec3 a = normalize(aim);
  Vec3 s = normalize(side - a * dot(side, a));
  if (length(s) < 0.5f) s = normalize(cross(a, std::fabs(a.y) < 0.9f ? Vec3{0, 1, 0} : Vec3{1, 0, 0}));
  return {a, s, cross(a, s)};
}

}  // namespace

Quat look_rotation(Vec3 aim, Vec3 side, Vec3 bind_aim, Vec3 bind_side) {
  const Frame t = orthonormal(aim, side), b = orthonormal(bind_aim, bind_side);
  // R = T · Bᵀ; column j of R = Σ_k T_k · B_k[j].
  auto col = [&](float (Vec3::*c)) {
    return t.aim * (b.aim.*c) + t.side * (b.side.*c) + t.third * (b.third.*c);
  };
  return from_basis(col(&Vec3::x), col(&Vec3::y), col(&Vec3::z));
}

}  // namespace chaos
