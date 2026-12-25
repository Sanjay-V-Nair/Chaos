#pragma once

// How well a posed clip matches the video, per frame (phase 4c design, "Scores").

#include "solve/camera.h"
#include "solve/contact_types.h"

#include <optional>
#include <span>
#include <vector>

namespace chaos {

inline constexpr float kZeroMatchErrPct = 8;    // 2D error, % of the box side, that scores 0
inline constexpr float kZeroMatchDirDeg = 30;   // rig limb direction difference that scores 0
inline constexpr float kZeroMatchSlideCm = 10;  // rig foot slide that scores 0

// World positions of the canonical joints on one frame; on a rig, only the mapped ones.
struct PosedFrame {
  std::array<Vec3, kBoneCount> joints{};
  std::array<bool, kBoneCount> mapped{};
};

struct VideoScore {
  float match;             // 0..100, from err_pct alone
  float err_px, err_pct;   // mean 2D distance; % of the box side
  float pos_cm;            // against the network's 3D after removing scale, turn and offset; -1 = not known
  float dir_deg, bend_deg;  // limb direction, elbow/knee bend, against the network's 3D; -1 = not known
  bool feet_hold;          // every planted foot is within 1 cm of where it landed
};

struct RigScore {
  float match;     // 0..100, the lower of the two below
  float dir_deg;   // limb direction in the image against the detected limbs, longer limbs weighing more
  float slide_cm;  // farthest a planted foot is from where it landed, at the subject's size
};

struct ClipScores {
  std::vector<std::optional<VideoScore>> video;  // per clip frame; nullopt = the subject is not seen
  std::vector<std::optional<RigScore>> rig;      // empty without a rig
};

// 2D distance of every seen joint from the posed one, % of the box side, with the camera offset fitted to this frame.
// Empty when the subject is not seen or fewer than four joints are.
std::vector<float> joint_errors_pct(const std::array<Vec3, kBoneCount>& joints, const Camera& cam, const FrameView& view);

// A frame needs four seen, mapped joints. cuts: ascending frames where a shot starts.
std::vector<std::optional<VideoScore>> score_video(std::span<const PosedFrame> frames, const Contacts& contacts,
                                                   std::span<const int> cuts, const Camera& cam,
                                                   std::span<const FrameView> views);
// metres_per_unit: subject size over rig size.
std::vector<std::optional<RigScore>> score_rig(std::span<const PosedFrame> frames, float metres_per_unit,
                                               const Contacts& contacts, std::span<const int> cuts, const Camera& cam,
                                               std::span<const FrameView> views);

// Mean over the scored frames; -1 when there are none.
template <class Score>
float mean_match(const std::vector<std::optional<Score>>& scores) {
  float sum = 0;
  int n = 0;
  for (const auto& s : scores)
    if (s) sum += s->match, ++n;
  return n ? sum / static_cast<float>(n) : -1;
}

}  // namespace chaos
