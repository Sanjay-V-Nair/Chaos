#pragma once

namespace chaos {

// Right-handed, Y up, Z forward, metres.
struct Vec3 {
  float x, y, z;
  bool operator==(const Vec3&) const = default;
};

Vec3 operator+(Vec3 a, Vec3 b);
Vec3 operator-(Vec3 a, Vec3 b);
Vec3 operator*(Vec3 v, float s);
float dot(Vec3 a, Vec3 b);
Vec3 cross(Vec3 a, Vec3 b);
float length(Vec3 v);
Vec3 normalize(Vec3 v);  // normalize of a zero vector is the zero vector

// Unit quaternion rotation.
struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
  bool operator==(const Quat&) const = default;
};

Quat operator*(Quat a, Quat b);
Quat conjugate(Quat q);
Quat normalize(Quat q);
Vec3 rotate(Quat q, Vec3 v);
Quat axis_angle(Vec3 axis, float radians);
// Shortest arc from one direction to another; opposite directions rotate π about a perpendicular axis.
Quat from_to(Vec3 from, Vec3 to);
// Geodesic angle in radians, [0, π]; q and -q are the same rotation.
float angle_between(Quat a, Quat b);

struct SwingTwist {
  Quat swing, twist;  // q = swing * twist; twist turns about the axis
};
SwingTwist swing_twist(Quat q, Vec3 twist_axis);

// Rotation that maps the bind frame (bind_aim, bind_side) onto (aim, side). side is made orthogonal to aim.
Quat look_rotation(Vec3 aim, Vec3 side, Vec3 bind_aim, Vec3 bind_side);

}  // namespace chaos
