#pragma once

#include "body3d/body_estimator.h"
#include "codec/clip_codec.h"
#include "solve/solve_clip.h"
#include "pose2d/detections_io.h"
#include "pose2d/pose_estimator.h"
#include "project/session.h"

#include <algorithm>
#include <atomic>
#include <span>
#include <filesystem>
#include <string>

namespace chaos {

struct Progress {
  std::atomic<float> fraction{0};
  std::atomic<bool> cancel{false};
};

// Decodes every frame, detects people, runs SAM 3D Body on boxes per wants_3d (bundled: see kMaxBundle), and finds
// camera cuts. Deep analysis
// (for hanging, flipping or hard-to-see performers) also detects on the image turned 180° and merges the
// upside-down finds; it roughly doubles detection time. At most kMaxBundle frames are held at a time, so memory does not grow with clip length. cancel is checked
// between frames → Errc::cancelled.
Result<DetectionCache> analyze_video(const std::filesystem::path& video, const std::string& source_hash,
                                     PoseEstimator& pose, BodyEstimator& body, Progress& progress, bool deep = false);

// The subject's detection per source frame: the session's subject, else auto_subject.
Result<std::vector<std::optional<Pose2D>>> session_track(const DetectionCache& cache, const SessionModel& session);
// session_track → solve_clip (session height, contact overrides).
Result<SolvedClip> solve_session(const DetectionCache& cache, const SessionModel& session, const SolveHooks& hooks = {});
// solve_session → Clip with the canonical skeleton.
struct Bake {
  Clip clip;
  RefineReport refine;
};
Result<Bake> bake_session(const DetectionCache& cache, const SessionModel& session, const SolveHooks& hooks = {});
// bake_session's clip.
Result<Clip> bake_clip(const DetectionCache& cache, const SessionModel& session);
// The canonical clip on the session's rig (load_fbx → map_bones → apply_fixes → retarget); nullopt without a rig.
Result<std::optional<RigMotion>> bake_rig(const Clip& canonical, const SessionModel& session);

inline constexpr float kMin3dBoxScore = 0.5f;  // fast analysis: weaker boxes keep 2D only

inline bool wants_3d(float box_score, bool deep) { return deep || box_score >= kMin3dBoxScore; }

// Adaptive 3D sampling (step-size control as in ODE solvers, interpolation as in sparse-frame pose methods): SAM 3D
// Body runs on the last frame of a bundle of up to kMaxBundle frames and the middle frames are interpolated, as long
// as every middle frame's 2D keypoints stay within kBundleTol × body height of the straight line between the bundle
// ends. Otherwise the bundle falls back to 3D on every frame and the step restarts at 1.
inline constexpr std::size_t kMaxBundle = 8;
inline constexpr float kBundleTol = 0.02f;

inline std::size_t next_bundle_step(std::size_t step, bool ok) { return ok ? std::min(2 * step, kMaxBundle) : 1; }

// True when the same people (boxes per wants_3d, matched by IoU) are in key, every inner frame and end, and every
// inner frame's confident 2D keypoints are each within kBundleTol × box height of the linear interpolation.
bool bundle_ok(const FrameDetections& key, std::span<const FrameDetections> inner, const FrameDetections& end, bool deep);
// Sets kp3d of the inner people that match a 3D person in both key and end, linear in frame index.
void fill_bundle(const FrameDetections& key, std::span<FrameDetections> inner, const FrameDetections& end);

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
