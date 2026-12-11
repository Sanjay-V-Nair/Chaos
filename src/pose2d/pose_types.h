#pragma once

#include "core/math.h"

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace chaos {

// Halpe-26 keypoint set (RTMPose body7-halpe26).
inline constexpr int kHalpeCount = 26;
extern const std::array<std::string_view, kHalpeCount> kHalpeNames;
extern const std::array<std::int16_t, kHalpeCount> kHalpeParents;  // tree rooted at 19 "hip" (-1)

struct Keypoint {
  float x, y, score;  // source-image pixels
};

inline constexpr int kMhrKeypoints = 70;  // SAM 3D Body keypoints, order of sam-3d-body metadata/mhr70.py

struct Pose2D {
  std::array<Keypoint, kHalpeCount> kp;
  std::array<float, 4> box;  // x1, y1, x2, y2
  float box_score;
  bool has_3d;                               // kp3d is valid (SAM 3D Body ran on this box)
  std::array<Vec3, kMhrKeypoints> kp3d;      // camera space: x right, y down, z away, metres
};

using FrameDetections = std::vector<Pose2D>;  // sorted by box_score, descending

}  // namespace chaos
