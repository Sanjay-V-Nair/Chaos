#pragma once

#include "core/error.h"
#include "core/math.h"
#include "pose2d/pose_types.h"

#include <array>
#include <optional>
#include <span>
#include <vector>

namespace chaos {

struct LiftedClip {
  std::vector<double> times;
  std::vector<std::array<Vec3, kHalpeCount>> joints;       // metres, Y up
  std::vector<std::array<float, kHalpeCount>> confidence;  // 0 where the joint or the whole frame was missing
};

// shortcut: orthographic and Z = 0; the Taylor lift replaces this in phase 2.
// Scale: subject height / median pixel height (head to lower heel). Ground: median lower-heel y.
// Origin: hip x of the first usable frame. Missing frames copy the nearest earlier (else later) pose.
Result<LiftedClip> naive_lift(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              float subject_height_m = 1.75f, float min_score = 0.3f);

}  // namespace chaos
