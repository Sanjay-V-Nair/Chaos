#include "pose2d/subject_track.h"

#include <algorithm>
#include <string>

namespace chaos {
namespace {

constexpr float kMinIou = 0.3f;

float iou(const std::array<float, 4>& a, const std::array<float, 4>& b) {
  const float iw = std::max(0.0f, std::min(a[2], b[2]) - std::max(a[0], b[0]));
  const float ih = std::max(0.0f, std::min(a[3], b[3]) - std::max(a[1], b[1]));
  const float inter = iw * ih;
  const float uni = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter;
  return uni > 0 ? inter / uni : 0.0f;
}

// Best match for `last` in `dets`, or nullopt below the IoU threshold.
std::optional<Pose2D> best_match(const FrameDetections& dets, const std::array<float, 4>& last) {
  const Pose2D* best = nullptr;
  float best_iou = kMinIou;
  for (const Pose2D& p : dets) {
    const float v = iou(p.box, last);
    if (v >= best_iou) {
      best_iou = v;
      best = &p;
    }
  }
  return best ? std::optional<Pose2D>(*best) : std::nullopt;
}

}  // namespace

Result<std::vector<std::optional<Pose2D>>> track_subject(std::span<const FrameDetections> frames, SubjectChoice choice) {
  if (choice.frame >= frames.size() || choice.index >= frames[choice.frame].size())
    return std::unexpected(make_error(Errc::invalid_argument, "subject choice is outside the clip"));

  std::vector<std::optional<Pose2D>> track(frames.size());
  track[choice.frame] = frames[choice.frame][choice.index];

  auto walk = [&](long from, long to, long step) {
    std::array<float, 4> last = track[choice.frame]->box;
    for (long f = from; f != to; f += step) {
      track[f] = best_match(frames[f], last);
      if (track[f]) last = track[f]->box;
    }
  };
  walk(static_cast<long>(choice.frame) + 1, static_cast<long>(frames.size()), 1);
  walk(static_cast<long>(choice.frame) - 1, -1, -1);
  return track;
}

Result<SubjectChoice> auto_subject(std::span<const FrameDetections> frames) {
  for (size_t f = 0; f < frames.size(); ++f) {
    if (frames[f].empty()) continue;
    if (frames[f].size() > 1)
      return std::unexpected(make_error(Errc::invalid_argument, std::to_string(frames[f].size()) + " people in frame " +
                                                                    std::to_string(f) + "; pick the subject"));
    return SubjectChoice{static_cast<std::uint32_t>(f), 0};
  }
  return std::unexpected(make_error(Errc::no_subject, "no person found in the clip"));
}

}  // namespace chaos
