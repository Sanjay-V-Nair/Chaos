#pragma once

#include "codec/clip_v0.h"
#include "pose2d/detections_io.h"
#include "pose2d/pose_estimator.h"
#include "project/session.h"

#include <atomic>
#include <filesystem>
#include <string>

namespace chaos {

struct Progress {
  std::atomic<float> fraction{0};
  std::atomic<bool> cancel{false};
};

// Decodes every frame and detects people in it. Frames are dropped once inferred, so memory does
// not grow with clip length. cancel is checked between frames → Errc::cancelled.
Result<DetectionCache> analyze_video(const std::filesystem::path& video, const std::string& source_hash,
                                     PoseEstimator& pose, Progress& progress);

// Track (session subject, else auto_subject) → naive_lift (session height) → ClipV0 with Halpe names.
Result<ClipV0> bake_clip(const DetectionCache& cache, const SessionModel& session);

}  // namespace chaos
