#pragma once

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

struct Pose2D {
  std::array<Keypoint, kHalpeCount> kp;
  std::array<float, 4> box;  // x1, y1, x2, y2
  float box_score;
};

using FrameDetections = std::vector<Pose2D>;  // sorted by box_score, descending

}  // namespace chaos
