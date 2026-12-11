#pragma once

// The project's cache of network outputs (boxes, 2D joints, SAM 3D Body keypoints) and shot cuts: a .chaos
// container with one critical DETS chunk (version 1).

#include "core/error.h"
#include "pose2d/pose_types.h"

#include <cstddef>
#include <span>
#include <string>
#include <vector>

namespace chaos {

struct DetectionCache {
  std::string source_hash;  // 16 hex chars: hash_file() of the analysed video
  std::vector<double> times;
  std::vector<FrameDetections> frames;
  std::vector<int> cuts;  // ascending frame indices where a new camera shot starts (never 0)
};

std::vector<std::byte> encode_detections(const DetectionCache& cache);
Result<DetectionCache> decode_detections(std::span<const std::byte> file);

}  // namespace chaos
