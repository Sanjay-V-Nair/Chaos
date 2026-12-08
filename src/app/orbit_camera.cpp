#include "app/orbit_camera.h"

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

constexpr float kNear = 0.05f, kFar = 100.f;

Vec3 sub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
Vec3 normalize(Vec3 v) {
  const float n = std::sqrt(dot(v, v));
  return {v.x / n, v.y / n, v.z / n};
}

Mat4 mul(const Mat4& a, const Mat4& b) {
  Mat4 r{};
  for (int c = 0; c < 4; ++c)
    for (int row = 0; row < 4; ++row)
      for (int k = 0; k < 4; ++k) r[c * 4 + row] += a[k * 4 + row] * b[c * 4 + k];
  return r;
}

Mat4 look_at(Vec3 eye, Vec3 target, Vec3 up) {
  const Vec3 f = normalize(sub(target, eye));
  const Vec3 s = normalize(cross(f, up));
  const Vec3 u = cross(s, f);
  return {s.x, u.x, -f.x, 0, s.y, u.y, -f.y, 0, s.z, u.z, -f.z, 0, -dot(s, eye), -dot(u, eye), dot(f, eye), 1};
}

// Right-handed view space (camera looks down -Z) to Vulkan clip space: y flipped, depth 0..1.
Mat4 perspective(float fov_y, float aspect) {
  const float f = 1.f / std::tan(fov_y / 2);
  Mat4 m{};
  m[0] = f / aspect;
  m[5] = -f;
  m[10] = kFar / (kNear - kFar);
  m[11] = -1;
  m[14] = kNear * kFar / (kNear - kFar);
  return m;
}

}  // namespace

Mat4 OrbitCamera::view_proj(float aspect) const {
  const Vec3 eye{target.x + distance * std::cos(pitch) * std::sin(yaw), target.y + distance * std::sin(pitch),
                 target.z + distance * std::cos(pitch) * std::cos(yaw)};
  return mul(perspective(fov_y, aspect), look_at(eye, target, {0, 1, 0}));
}

void OrbitCamera::orbit(float dx, float dy) {
  yaw += dx;
  pitch = std::clamp(pitch + dy, -1.5f, 1.5f);
}

void OrbitCamera::zoom(float factor) { distance = std::clamp(distance * factor, 0.5f, 50.f); }

}  // namespace chaos
