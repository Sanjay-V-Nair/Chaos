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

double time_of(const ClipTiming& c, size_t k) { return c.start_s + static_cast<double>(k) / c.rate_hz; }

// The cuts learned_lift counts: inside the clip, strictly ascending.
std::vector<int> used_cuts(std::span<const int> cuts, size_t frames) {
  std::vector<int> out;
  for (int c : cuts)
    if (c > 0 && static_cast<size_t>(c) < frames && (out.empty() || c > out.back())) out.push_back(c);
  return out;
}

}  // namespace

std::vector<int> baked_cuts(std::span<const double> times, std::span<const int> source_cuts, const ClipTiming& timing) {
  std::vector<int> out;
  size_t k = 0;
  for (int c : used_cuts(source_cuts, times.size())) {
    while (k < timing.frames && time_of(timing, k) < times[static_cast<size_t>(c)]) ++k;
    if (k < timing.frames) out.push_back(static_cast<int>(k));
  }
  return out;
}

std::vector<FrameView> observe(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                               std::span<const int> source_cuts, const ClipTiming& timing) {
  const std::vector<int> cuts = used_cuts(source_cuts, times.size());
  const double reach = 1.5 * source_interval(times);
  std::vector<FrameView> out(timing.frames);
  size_t shot = 0;
  for (size_t k = 0; k < out.size(); ++k) {
    const double t = time_of(timing, k);
    while (shot < cuts.size() && times[static_cast<size_t>(cuts[shot])] <= t) ++shot;
    const size_t a = shot == 0 ? 0 : static_cast<size_t>(cuts[shot - 1]);
    const size_t b = shot < cuts.size() ? static_cast<size_t>(cuts[shot]) : times.size();
    const auto later = static_cast<size_t>(std::lower_bound(times.begin() + a, times.begin() + b, t) - times.begin());
    size_t best = std::min(later, b - 1);
    if (later > a && std::fabs(times[later - 1] - t) <= std::fabs(times[best] - t)) best = later - 1;
    if (track[best] && std::fabs(times[best] - t) <= reach) out[k] = view_of(*track[best]);
  }
  return out;
}

}  // namespace chaos
