#pragma once

#include "core/error.h"
#include "pose2d/pose_types.h"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace chaos {

struct SubjectChoice {
  std::uint32_t frame;  // frame where the user picked the subject
  std::uint32_t index;  // detection index within that frame
  bool operator==(const SubjectChoice&) const = default;
};

// Follows the chosen detection forward and backward. Within a shot, each frame takes the detection with
// box IoU >= 0.3 against the last match that scores best on IoU minus the root-relative 3D pose distance
// (mean over 13 body keypoints, in torso lengths). At a cut (frame in `cuts`, or the frame before it when
// walking backward) boxes are ignored and the detection whose bone-length proportions are closest to the
// last match is taken, if within 0.1. No match → nullopt (subject lost) for that frame; matching continues
// from the last found detection.
Result<std::vector<std::optional<Pose2D>>> track_subject(std::span<const FrameDetections> frames, SubjectChoice choice,
                                                         std::span<const int> cuts);

// Intersection over union of two (x1, y1, x2, y2) boxes.
float iou(const std::array<float, 4>& a, const std::array<float, 4>& b);

// A detection made on the image turned 180° (width w, height h), mapped back to upright image coordinates.
Pose2D rotate180(const Pose2D& p, int w, int h);

// Head (Halpe 17) below the hip centre (19) in the image.
bool upside_down(const Pose2D& p);

// Adds `more` to `into`: a box overlapping one already there (IoU > 0.5) replaces it only if it scores higher.
// Result sorted by box score, descending.
void merge_detections(FrameDetections& into, const FrameDetections& more);

// First frame with any detection. no_subject if none; invalid_argument naming the count if that
// frame has several people, so the UI asks the user to pick.
Result<SubjectChoice> auto_subject(std::span<const FrameDetections> frames);

}  // namespace chaos
