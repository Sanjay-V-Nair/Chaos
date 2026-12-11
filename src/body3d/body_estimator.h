#pragma once

// SAM 3D Body, one person box → 70 MHR keypoints in camera space (spec §8.3). Learned stage; its output is cached.

#include "core/error.h"
#include "core/image.h"
#include "core/math.h"
#include "pose2d/pose_types.h"

#include <array>
#include <filesystem>
#include <memory>

namespace chaos {

struct Body3D {
  std::array<Vec3, kMhrKeypoints> kp;  // camera space incl. cam_t: x right, y down, z away, metres
  Vec3 cam_t;                          // body root translation in camera space, metres
  float focal_px;                      // focal length used; principal point is the image centre
};

class BodyEstimator {
 public:
  // dir holds backbone_fp32.onnx(.data), decoder_fp16.onnx(.data), pipeline.gguf, body_model.lbs,
  // keypoint_mapping.bin. io if a file is missing; invalid_argument if a model fails to load.
  // CPU only: the CoreML EP aborts the process (MPS graph verification) on this backbone.
  static Result<std::unique_ptr<BodyEstimator>> create(const std::filesystem::path& dir);
  ~BodyEstimator();
  BodyEstimator(const BodyEstimator&) = delete;
  BodyEstimator& operator=(const BodyEstimator&) = delete;

  // box = x1, y1, x2, y2 in image pixels. Focal length = image diagonal.
  Result<Body3D> estimate(ImageView img, const std::array<float, 4>& box);

 private:
  struct Impl;
  BodyEstimator() = default;
  std::unique_ptr<Impl> impl_;
};

}  // namespace chaos
