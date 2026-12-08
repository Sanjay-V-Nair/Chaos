#include "solve/naive_lift.h"

#include <algorithm>
#include <array>
#include <utility>

namespace chaos {
namespace {

constexpr int kNose = 0, kAnkleL = 15, kAnkleR = 16, kHead = 17, kNeck = 18, kHip = 19, kHeelL = 24, kHeelR = 25;

// A landmark and its height above the floor as a fraction of body height (Drillis-Contini proportions).
struct Landmark {
  std::array<int, 2> joints;  // same joint twice for single landmarks
  float height;
};
// Tried in order: the first tier with a usable joint wins, so occluded heels or a lowered face
// fall back to ankles/knees or nose/neck instead of dropping the frame.
constexpr std::array<Landmark, 3> kTop{{{{kHead, kHead}, 1.0f}, {{kNose, kNose}, 0.92f}, {{kNeck, kNeck}, 0.82f}}};
constexpr std::array<Landmark, 3> kBottom{{{{kHeelL, kHeelR}, 0.0f}, {{kAnkleL, kAnkleR}, 0.039f}, {{13, 14}, 0.285f}}};
constexpr float kInferredScore = 0.49f;  // below the green threshold: inferred joints draw amber

float median(std::vector<float> v) {
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  return v[mid];
}

struct Pick {
  float y;
  float height;
};

// The lowest image point (largest y) among usable joints of the first usable tier.
template <size_t N>
std::optional<Pick> pick(const Pose2D& p, const std::array<Landmark, N>& tiers, float min_score, bool lowest) {
  for (const auto& t : tiers) {
    std::optional<float> y;
    for (int j : t.joints)
      if (p.kp[j].score >= min_score) y = y ? (lowest ? std::max(*y, p.kp[j].y) : std::min(*y, p.kp[j].y)) : p.kp[j].y;
    if (y) return Pick{*y, t.height};
  }
  return std::nullopt;
}

// Fills weak heels from ankles and a weak head from nose or neck, in world space (metres).
void infer_missing(const Pose2D& p, float min_score, float height_m, std::array<Vec3, kHalpeCount>& j,
                   std::array<float, kHalpeCount>& conf) {
  for (auto [heel, ankle] : {std::pair{kHeelL, kAnkleL}, std::pair{kHeelR, kAnkleR}}) {
    if (p.kp[heel].score >= min_score || p.kp[ankle].score < min_score) continue;
    j[heel] = {j[ankle].x, j[ankle].y - 0.039f * height_m, j[ankle].z};
    conf[heel] = std::min(p.kp[ankle].score, kInferredScore);
  }
  if (p.kp[kHead].score >= min_score) return;
  for (const auto& t : {kTop[1], kTop[2]}) {
    const int src = t.joints[0];
    if (p.kp[src].score < min_score) continue;
    j[kHead] = {j[src].x, j[src].y + (1.0f - t.height) * height_m, j[src].z};
    conf[kHead] = std::min(p.kp[src].score, kInferredScore);
    return;
  }
}

}  // namespace

Result<LiftedClip> naive_lift(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              float subject_height_m, float min_score) {
  if (!(subject_height_m > 0.5f && subject_height_m < 2.5f))
    return std::unexpected(make_error(Errc::invalid_argument, "subject height must be between 0.5 and 2.5 m"));
  if (times.size() != track.size())
    return std::unexpected(make_error(Errc::invalid_argument, "times and track differ in length"));

  // Every frame votes: body height in pixels and floor line, from whichever landmarks it shows.
  std::vector<float> heights, grounds;
  for (const auto& p : track) {
    if (!p) continue;
    const auto top = pick(*p, kTop, min_score, false);
    const auto bottom = pick(*p, kBottom, min_score, true);
    if (!top || !bottom || bottom->y <= top->y) continue;
    const float h = (bottom->y - top->y) / (top->height - bottom->height);
    heights.push_back(h);
    grounds.push_back(bottom->y + bottom->height * h);
  }
  if (heights.empty())
    return std::unexpected(make_error(Errc::no_subject, "no frame shows both a head landmark and a leg landmark"));

  const float scale = subject_height_m / median(heights);
  const float ground = median(grounds);
  const auto first = std::find_if(track.begin(), track.end(), [](const auto& p) { return p.has_value(); });
  const float origin_x = (*first)->kp[kHip].x;

  LiftedClip out;
  out.times.assign(times.begin(), times.end());
  out.joints.resize(track.size());
  out.confidence.resize(track.size());
  for (size_t f = 0; f < track.size(); ++f) {
    if (!track[f]) continue;
    for (int j = 0; j < kHalpeCount; ++j) {
      const Keypoint& k = track[f]->kp[j];
      out.joints[f][j] = {(k.x - origin_x) * scale, (ground - k.y) * scale, 0.0f};
      out.confidence[f][j] = k.score >= min_score ? k.score : 0.0f;
    }
    infer_missing(*track[f], min_score, subject_height_m, out.joints[f], out.confidence[f]);
  }

  // Fill missing frames: carry the previous pose, or the next one for leading gaps. Confidence stays 0.
  const size_t first_valid = static_cast<size_t>(first - track.begin());
  for (size_t f = 0; f < track.size(); ++f) {
    if (track[f]) continue;
    out.joints[f] = out.joints[f < first_valid ? first_valid : f - 1];
    out.confidence[f].fill(0.0f);
  }
  return out;
}

}  // namespace chaos
