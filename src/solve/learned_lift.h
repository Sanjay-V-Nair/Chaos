#pragma once

// Learned 3D lift (spec §8.4): SAM 3D Body keypoints of the tracked subject → world Halpe-26 points and
// bone heads, cleaned and filtered per camera shot.

#include "core/error.h"
#include "pose2d/pose_types.h"
#include "solve/skeleton.h"

#include <array>
#include <vector>
#include <optional>
#include <span>

namespace chaos {

inline constexpr float kFilledScore = 0.3f;  // score given to filled joints (usable, drawn amber)

struct Lifted3D {
  double rate_hz = 30, start_s = 0;
  std::vector<std::array<Vec3, kBoneCount>> joints;  // world, metres; bone heads in canonical order
  std::vector<std::array<float, kBoneCount>> confidence;
  // Every Halpe point in metres (head top derived from neck and ears, hip centre from the hips).
  std::vector<std::array<Vec3, kHalpeCount>> halpe;
  std::vector<std::array<float, kHalpeCount>> halpe_score;  // track score per Halpe point
  std::vector<int> cuts;  // ascending sample indices where a new camera shot starts
  // Per sample, left/right elbow front (cubital fossa − olecranon): fixes arm twist even when the arm is
  // straight. Empty when unknown.
  std::vector<std::array<Vec3, 2>> elbow_front;
};

// clamp(round(1 / median dt), 24, 60); 30 for fewer than two samples.
double bake_rate(std::span<const double> times);

// Per frame, MHR-70 camera space (x right, y down, z away) → world (x, −y, −z). Per shot (frames between
// cuts): reject joints whose bone exceeds 1.15 × the shot median or that move faster than 12 m/s (20 m/s for
// hands and feet), fill gaps linearly in time (score kFilledScore; seen joints keep their 2D keypoint score), translate so the first frame's hip centre is at x = z = 0 and
// the lowest point of the shot at y = 0, then resample to bake_rate(times) and low-pass with
// butterworth_zero_lag (kBodyCutoffHz; kEndCutoffHz for end joints). Never smooths across a cut. Positions
// are finally scaled so the body's standing height is height_m. Errc::no_subject when no frame has 3D.
Result<Lifted3D> learned_lift(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              std::span<const int> cuts, float height_m);

}  // namespace chaos
