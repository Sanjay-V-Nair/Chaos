#include "solve/solve_clip.h"

#include "solve/foot_lock.h"
#include "solve/learned_lift.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace chaos {

namespace {

constexpr float kSeen = 0.3f;
constexpr int kVisibilityBlend = 3;  // frames each side

bool seen(const BodyAnim& a, size_t f, int b) { return a.confidence[f][b] >= kSeen; }

// Bones not seen in a frame fade to the rest pose; runs shorter than a quarter second are ignored so a bone
// does not flicker.
void rest_unseen_bones(BodyAnim& a) {
  const size_t n = a.local.size();
  const size_t min_run = std::max<size_t>(3, static_cast<size_t>(a.rate_hz / 4));
  for (int b = 1; b < kBoneCount; ++b) {
    const auto child = std::find(kBoneParents.begin(), kBoneParents.end(), b);
    const int c = child == kBoneParents.end() ? -1 : static_cast<int>(child - kBoneParents.begin());
    std::vector<float> vis(n);
    for (size_t f = 0; f < n; ++f) vis[f] = seen(a, f, b) && (c < 0 || seen(a, f, c)) ? 1.0f : 0.0f;
    for (float from : {0.0f, 1.0f})  // drop short hidden runs, then short visible runs
      for (size_t i = 0; i < n;) {
        size_t j = i;
        while (j < n && vis[j] == vis[i]) ++j;
        if (vis[i] == from && j - i < min_run && n > min_run)
          for (size_t k = i; k < j; ++k) vis[k] = 1 - from;
        i = j;
      }
    for (size_t f = 0; f < n; ++f) {
      float sum = 0;
      int cnt = 0;
      for (size_t k = f >= kVisibilityBlend ? f - kVisibilityBlend : 0; k <= std::min(n - 1, f + kVisibilityBlend); ++k) {
        sum += vis[k];
        ++cnt;
      }
      const float w = sum / static_cast<float>(cnt);
      Quat& q = a.local[f][b];
      const float sign = q.w < 0 ? -1.0f : 1.0f;  // shortest way from identity
      q = w <= 0 ? Quat{} : normalize(Quat{(1 - w) + w * sign * q.w, w * sign * q.x, w * sign * q.y, w * sign * q.z});
      a.confidence[f][b] *= w;
    }
  }
}

}  // namespace

Result<SolvedClip> solve_clip(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              std::span<const int> cuts, const SolveSettings& s) {
  auto lifted = learned_lift(times, track, cuts, s.height_m);
  if (!lifted) return std::unexpected(lifted.error());
  auto anim = solve_rotations(*lifted, s.height_m);
  if (!anim) return std::unexpected(anim.error());
  Contacts contacts = detect_contacts(*anim, s.height_m, s.contact_overrides);
  if (!s.full_body)
    for (size_t f = 0; f < contacts.size(); ++f) {
      if (!seen(*anim, f, LeftFoot) || !seen(*anim, f, LeftToes)) contacts[f] &= ~1u;
      if (!seen(*anim, f, RightFoot) || !seen(*anim, f, RightToes)) contacts[f] &= ~2u;
    }
  for (const auto& o : s.contact_overrides)  // the user's "Plant" wins over unseen feet
    for (size_t f = o.first; o.planted && f <= o.last && f < contacts.size(); ++f) contacts[f] |= 1u << static_cast<int>(o.foot);
  BodyAnim locked = lock_feet(*anim, contacts, s.height_m);
  if (!s.full_body) rest_unseen_bones(locked);
  return SolvedClip{std::move(locked), std::move(contacts), camera_moving(track, cuts)};
}

SolveMetrics measure(const SolvedClip& clip) {
  constexpr float kToDeg = 180 / std::numbers::pi_v<float>;
  const auto& q = clip.anim.local;
  SolveMetrics m{foot_skate_m(clip.anim, clip.contacts), 0, 0, clip.camera_moving};
  std::vector<float> jitter;
  for (size_t f = 1; f < q.size(); ++f) {
    bool flip = false;
    for (int b = 0; b < kBoneCount; ++b) {
      const float step = angle_between(q[f - 1][b], q[f][b]) * kToDeg;
      flip = flip || step > 30;
      if (f + 1 < q.size()) jitter.push_back(std::fabs(step - angle_between(q[f][b], q[f + 1][b]) * kToDeg));
    }
    m.flips += flip;
  }
  if (!jitter.empty()) {
    const size_t k = jitter.size() * 95 / 100;
    std::nth_element(jitter.begin(), jitter.begin() + k, jitter.end());
    m.jitter_p95_deg = jitter[k];
  }
  return m;
}

}  // namespace chaos

namespace chaos {

bool camera_moving(std::span<const std::optional<Pose2D>> track, std::span<const int> cuts) {
  constexpr float kMinTurn = 0.5f * std::numbers::pi_v<float> / 180;
  // Yaw about the camera's vertical (y) axis; camera space has z away from the camera.
  const auto yaw = [](Vec3 v) { return std::atan2(v.x, v.z); };
  const auto turn = [](float a, float b) { return std::remainder(b - a, 2 * std::numbers::pi_v<float>); };
  int pairs = 0, pans = 0;
  for (size_t f = 1; f < track.size(); ++f) {
    const auto &p = track[f - 1], &q = track[f];
    if (!p || !q || !p->has_3d || !q->has_3d || std::find(cuts.begin(), cuts.end(), static_cast<int>(f)) != cuts.end())
      continue;
    const auto hip = [](const Pose2D& x) { return (x.kp3d[9] + x.kp3d[10]) * 0.5f; };
    const auto shoulders = [](const Pose2D& x) { return x.kp3d[5] - x.kp3d[6]; };
    const float sight = turn(yaw(hip(*p)), yaw(hip(*q)));
    const float body = turn(yaw(shoulders(*p)), yaw(shoulders(*q)));
    ++pairs;
    pans += std::fabs(sight) > kMinTurn && std::fabs(body - sight) < 0.5f * std::fabs(sight);
  }
  return pairs > 0 && 2 * pans >= pairs;
}

}  // namespace chaos
