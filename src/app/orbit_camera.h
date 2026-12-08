#pragma once

#include "core/math.h"

#include <array>

namespace chaos {

using Mat4 = std::array<float, 16>;  // column-major: m[col * 4 + row]

// Orbits a target point. Right-handed, Y up; produces Vulkan clip space (y down, depth 0..1).
struct OrbitCamera {
  Vec3 target{0, 0.9f, 0};
  float yaw = 0, pitch = 0.2f, distance = 4.0f, fov_y = 1.0472f;  // 60°

  Mat4 view_proj(float aspect) const;
  void orbit(float dx, float dy);  // radians; pitch clamped to ±1.5
  void zoom(float factor);         // distance clamped to [0.5, 50]
};

}  // namespace chaos
