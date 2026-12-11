#pragma once

#include "body3d/body_estimator.h"
#include "codec/clip_v0.h"
#include "solve/solve_clip.h"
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

// Decodes every frame, detects people on the image and on the image turned 180° (merged), runs SAM 3D Body on
// every box, and finds
// camera cuts. Frames are dropped once inferred, so memory does not grow with clip length. cancel is checked
// between frames → Errc::cancelled.
Result<DetectionCache> analyze_video(const std::filesystem::path& video, const std::string& source_hash,
                                     PoseEstimator& pose, BodyEstimator& body, Progress& progress);

// Track (session subject, else auto_subject) → solve_clip (session height, contact overrides).
Result<SolvedClip> solve_session(const DetectionCache& cache, const SessionModel& session);
// solve_session → ClipV0 with the canonical skeleton.
Result<ClipV0> bake_clip(const DetectionCache& cache, const SessionModel& session);

inline constexpr float kDrawnBoxScore = 2.0f;  // box_score of detections made from user-drawn boxes

// For every frame covered by the box keys (box_at), runs 2D keypoints and SAM 3D Body on the interpolated box and
// puts the result first in that frame's detections with box_score kDrawnBoxScore. Earlier drawn-box detections are
// removed first. cancel is checked between frames → Errc::cancelled.
Result<DetectionCache> track_boxes(const std::filesystem::path& video, const DetectionCache& cache,
                                   std::span<const SubjectBox> keys, PoseEstimator& pose, BodyEstimator& body,
                                   Progress& progress);

// Non-empty when the subject's box centre moves less than a quarter of its height over the whole clip while some
// frame shows several people: the pick is probably a bystander (a statue, a crew member) rather than the performer.
std::string still_subject_warning(const DetectionCache& cache, const SessionModel& session);

}  // namespace chaos
