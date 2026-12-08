#pragma once

// Pre- and post-processing for YOLOX and RTMPose, matching the models' pipeline.json
// (and rtmlib). Pure functions so they are tested without the models.

#include "core/image.h"
#include "pose2d/pose_types.h"

#include <array>
#include <span>
#include <vector>

namespace chaos {

inline constexpr int kDetectorSize = 640;
inline constexpr int kPoseWidth = 192;
inline constexpr int kPoseHeight = 256;
inline constexpr int kSimccX = kPoseWidth * 2;  // split ratio 2
inline constexpr int kSimccY = kPoseHeight * 2;

struct Letterbox {
  std::vector<float> chw;  // 3 × size × size
  float ratio;             // model pixels per source pixel
};

// Keep-ratio resize to fit size×size, image at top-left, pad 114, BGR, no normalisation.
Letterbox letterbox_bgr(ImageView img, int size = kDetectorSize);

struct CropBox {
  float cx, cy, w, h;  // source pixels
};

// Box → centre/size with padding 1.25, then widened to the 192:256 aspect.
CropBox crop_box(const std::array<float, 4>& box_xyxy);

// 192×256 bilinear affine crop, RGB, (v - mean) / std; outside the image is 0 before normalisation.
std::vector<float> affine_crop_rgb(ImageView img, const CropBox& box);

// SimCC argmax per joint, mapped back to source pixels. score = mean of the x and y maxima;
// a joint with score <= 0 is (-1, -1).
std::array<Keypoint, kHalpeCount> decode_simcc(std::span<const float> simcc_x, std::span<const float> simcc_y,
                                               const CropBox& box);

}  // namespace chaos
