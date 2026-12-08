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
};

// Follows the chosen detection forward and backward, taking in each frame the detection with the
// highest box IoU against the last match. IoU < 0.3 or no detections → nullopt (subject lost) for
// that frame; matching then continues from the last found box.
Result<std::vector<std::optional<Pose2D>>> track_subject(std::span<const FrameDetections> frames, SubjectChoice choice);

// First frame with any detection. no_subject if none; invalid_argument naming the count if that
// frame has several people, so the UI asks the user to pick.
Result<SubjectChoice> auto_subject(std::span<const FrameDetections> frames);

}  // namespace chaos
