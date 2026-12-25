#pragma once

// The pinhole camera behind the cached keypoints (phase 4c design, "Camera").

#include "core/error.h"
#include "solve/observations.h"

#include <array>
#include <optional>
#include <span>

namespace chaos {

struct Camera {
  double f, cx, cy;  // source-image pixels
};

// Least squares over every joint with score ≥ 0.6: the network's 3D points must land on their 2D points. One camera
// per clip, also across cuts, because the network assumes the same one everywhere. invalid_argument below 50 points.
Result<Camera> fit_camera(std::span<const std::optional<Pose2D>> track);

// Pixel position of a world point; camera space is (x, −y, −z) + t.
std::array<double, 2> project(const Camera& cam, Vec3 world, Vec3 t);

// The t that puts the posed joints (canonical bone heads) on the frame's seen 2D joints; nullopt below 4 seen.
std::optional<Vec3> fit_translation(const Camera& cam, std::span<const Vec3, kBoneCount> joints, const FrameView& view);

}  // namespace chaos
