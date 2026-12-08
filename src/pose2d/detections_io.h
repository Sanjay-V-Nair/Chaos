#pragma once

// The project's cache of 2D detections: a .chaos container with one critical DETS chunk.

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
};

std::vector<std::byte> encode_detections(const DetectionCache& cache);
Result<DetectionCache> decode_detections(std::span<const std::byte> file);

}  // namespace chaos
