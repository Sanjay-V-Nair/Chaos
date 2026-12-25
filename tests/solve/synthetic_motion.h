#pragma once

// Test-only ground truth: known 3D motions of the canonical skeleton, projected to Halpe-26 2D tracks.

#include "solve/camera.h"
#include "core/math.h"
#include "pose2d/pose_types.h"
#include "solve/skeleton.h"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace chaos::test {

enum class Motion { stand, squat, arm_raise, turn_180, walk_in_place, jump };

inline constexpr float kPxPerM = 300.0f;
inline constexpr float kGroundPx = 900.0f;
inline constexpr float kOriginPx = 640.0f;
inline constexpr float kCameraZ = 4.0f;  // 3D keypoints: camera at world z = 4 looking down −z
struct Synthetic {
  std::vector<double> times;
  std::vector<std::optional<Pose2D>> track;
  std::vector<std::array<Quat, kBoneCount>> local;
  std::vector<Vec3> root;
  std::vector<std::array<Vec3, kBoneCount>> joints;  // ground-truth world bone heads
  std::vector<std::array<Vec3, kHalpeCount>> halpe;  // ground-truth world Halpe points
  Skeleton skel;
};

// 30 Hz, orthographic projection (u = 640 + 300·x, v = 900 − 300·y), Gaussian pixel noise with a fixed seed.
// Each pose also carries SAM-style camera-space 3D keypoints (x, −y, kCameraZ − z) with the same noise in metres.
Synthetic make_motion(Motion m, double seconds, float height_m, float sigma_px, std::uint32_t seed);

// Rewrites the 2D points and boxes as `cam` sees the true joints from (0, 0, kCameraZ): the 2D and 3D then agree, as in
// a real cache.
void make_perspective(Synthetic& s, const Camera& cam, float sigma_px, std::uint32_t seed);

}  // namespace chaos::test
