#pragma once

// What the video shows of the subject on each baked frame: the 2D joints Refine and the scores compare against.

#include "pose2d/pose_types.h"
#include "solve/skeleton.h"

#include <array>
#include <optional>
#include <span>
#include <vector>

namespace chaos {

// Halpe-26 index → MHR-70 index; -1: derived (17 head top, 19 hip centre).
inline constexpr std::array<int, kHalpeCount> kHalpeToMhr{0,  1,  2,  3,  4,  5,  6,  7,  8,  62, 41, 9,  10,
                                                          11, 12, 13, 14, -1, 69, -1, 15, 18, 16, 19, 17, 20};

inline constexpr int kScoredCount = 14;
// Bones whose head is a joint the 2D detector sees.
inline constexpr std::array<int, kScoredCount> kScoredBones{
    LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm, RightLowerArm, RightHand, LeftUpperLeg,
    LeftLowerLeg, LeftFoot,     LeftToes, RightUpperLeg, RightLowerLeg, RightFoot, RightToes};

inline constexpr float kSeenScore = 0.3f;

struct SeenJoint {
  float u = 0, v = 0;  // source-image pixels
  float score = 0;     // 0 = below kSeenScore
  Vec3 net{};          // the network's 3D point, world axes, camera at the origin
};

struct FrameView {
  float box_side = 0;  // longer side of the subject's box; 0 = nobody here
  bool has_3d = false;
  std::array<SeenJoint, kScoredCount> joints{};  // by kScoredBones
};

// When each frame of a baked clip happens.
struct ClipTiming {
  double rate_hz, start_s;
  size_t frames;
};

// Baked frames where a shot starts, as learned_lift places them. source_cuts: ascending source-frame indices.
std::vector<int> baked_cuts(std::span<const double> times, std::span<const int> source_cuts, const ClipTiming& timing);

// Per baked frame: the source frame nearest in time, from the same shot and at most 1.5 source intervals away.
std::vector<FrameView> observe(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                               std::span<const int> source_cuts, const ClipTiming& timing);

}  // namespace chaos
