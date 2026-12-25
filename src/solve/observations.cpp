#include "solve/observations.h"

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

FrameView view_of(const Pose2D& p) {
  FrameView v;
  v.box_side = std::max(p.box[2] - p.box[0], p.box[3] - p.box[1]);
  v.has_3d = p.has_3d;
  for (size_t i = 0; i < kScoredBones.size(); ++i) {
    const int j = kBoneFromHalpe[kScoredBones[i]];
    const Vec3 n = p.kp3d[kHalpeToMhr[j]];
    v.joints[i] = {p.kp[j].x, p.kp[j].y, p.kp[j].score >= kSeenScore ? p.kp[j].score : 0, {n.x, -n.y, -n.z}};
  }
  return v;
}

double source_interval(std::span<const double> times) {
  if (times.size() < 2) return 1.0 / 30;
  std::vector<double> dt;
  for (size_t i = 1; i < times.size(); ++i) dt.push_back(times[i] - times[i - 1]);
  std::nth_element(dt.begin(), dt.begin() + dt.size() / 2, dt.end());
  return dt[dt.size() / 2];
}

long shot_of(std::span<const int> cuts, size_t frame) {
  return std::upper_bound(cuts.begin(), cuts.end(), static_cast<int>(frame)) - cuts.begin();
}

}  // namespace

std::vector<FrameView> observe(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                               std::span<const int> source_cuts, const BodyAnim& anim) {
  std::vector<int> cuts;  // the shots learned_lift counts: inside the clip, strictly ascending
  for (int c : source_cuts)
    if (c > 0 && static_cast<size_t>(c) < times.size() && (cuts.empty() || c > cuts.back())) cuts.push_back(c);
  const double reach = 1.5 * source_interval(times);
  std::vector<FrameView> out(anim.local.size());
  for (size_t k = 0; k < out.size(); ++k) {
    const double t = anim.start_s + static_cast<double>(k) / anim.rate_hz;
    const long shot = shot_of(anim.cuts, k);
    const size_t a = shot == 0 ? 0 : static_cast<size_t>(cuts[static_cast<size_t>(shot) - 1]);
    const size_t b = static_cast<size_t>(shot) < cuts.size() ? static_cast<size_t>(cuts[static_cast<size_t>(shot)]) : times.size();
    const auto later = static_cast<size_t>(std::lower_bound(times.begin() + a, times.begin() + b, t) - times.begin());
    size_t best = std::min(later, b - 1);
    if (later > a && std::fabs(times[later - 1] - t) <= std::fabs(times[best] - t)) best = later - 1;
    if (track[best] && std::fabs(times[best] - t) <= reach) out[k] = view_of(*track[best]);
  }
  return out;
}

}  // namespace chaos
