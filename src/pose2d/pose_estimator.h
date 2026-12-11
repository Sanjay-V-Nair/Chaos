#pragma once

#include "core/error.h"
#include "core/image.h"
#include "pose2d/pose_types.h"

#include <filesystem>
#include <functional>
#include <memory>

namespace chaos {

struct PoseModelPaths {
  std::filesystem::path detector;  // YOLOX end2end.onnx
  std::filesystem::path pose;      // RTMPose Halpe-26 end2end.onnx
  std::filesystem::path body;      // SAM 3D Body model folder (CHAOS_SAM3DB_DIR)
};

struct PoseOptions {
  bool coreml = true;  // falls back to CPU with a warning if unavailable
  float min_box_score = 0.3f;  // low on purpose: the subject tracker, not the detector, rejects strays
};

// Person detection + 2D keypoints. The only learned stage of the engine.
class PoseEstimator {
 public:
  static Result<std::unique_ptr<PoseEstimator>> create(const PoseModelPaths& paths, PoseOptions opt = {});
  ~PoseEstimator();
  PoseEstimator(const PoseEstimator&) = delete;
  PoseEstimator& operator=(const PoseEstimator&) = delete;

  // Every person with box score >= min_box_score, sorted by box score descending.
  Result<FrameDetections> detect(ImageView img);
  // 2D keypoints for a given box (e.g. one the user drew); box_score is left 0.
  Result<Pose2D> pose_in_box(ImageView img, const std::array<float, 4>& box);
  bool using_coreml() const { return coreml_; }

 private:
  struct Impl;
  PoseEstimator() = default;

  std::unique_ptr<Impl> impl_;
  PoseOptions opt_{};
  bool coreml_ = false;
};

// Calls load(true) when CoreML is wanted; if that throws, logs a warning and calls load(false).
// Returns whether CoreML ended up in use; an exception from the CPU load becomes an error.
Result<bool> load_with_cpu_fallback(bool want_coreml, const std::function<void(bool coreml)>& load);

}  // namespace chaos
