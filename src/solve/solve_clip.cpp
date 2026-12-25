#include "solve/solve_clip.h"

#include "solve/foot_lock.h"
#include "solve/kinematics.h"
#include "solve/learned_lift.h"
#include "solve/score.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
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

Quat aligned(Quat q, Quat ref) {  // q or -q, whichever is on ref's side
  return q.w * ref.w + q.x * ref.x + q.y * ref.y + q.z * ref.z < 0 ? Quat{-q.w, -q.x, -q.y, -q.z} : q;
}

Quat mean(std::span<const Quat> qs) {
  Quat sum{0, 0, 0, 0};
  for (Quat q : qs) {
    q = aligned(q, qs[0]);
    sum = {sum.w + q.w, sum.x + q.x, sum.y + q.y, sum.z + q.z};
  }
  return normalize(sum);
}

}  // namespace

void hold_still_bones(BodyAnim& a, float hold_deg) {
  if (hold_deg <= 0) return;
  constexpr float kToRad = std::numbers::pi_v<float> / 180;
  constexpr size_t kBlend = 3;
  const size_t n = a.local.size();
  const size_t min_run = std::max<size_t>(kBlend * 2 + 1, static_cast<size_t>(a.rate_hz / 3));
  std::vector<size_t> shot_end(n, n);  // first frame of the next shot
  for (size_t f = n; f-- > 0;)
    shot_end[f] = f + 1 < n && std::find(a.cuts.begin(), a.cuts.end(), static_cast<int>(f + 1)) == a.cuts.end()
                      ? shot_end[f + 1]
                      : f + 1;
  for (int b = 0; b < kBoneCount; ++b) {
    std::vector<Quat> q(n);
    for (size_t f = 0; f < n; ++f) q[f] = a.local[f][b];
    const auto limit = [&](size_t f) { return hold_deg * kToRad / std::clamp(a.confidence[f][b], 0.25f, 1.0f); };
    for (size_t i = 0; i < n;) {
      Quat m = q[i];
      size_t j = i + 1;
      for (; j < shot_end[i]; ++j) {
        const Quat next = mean(std::span(q).subspan(i, j - i + 1));
        if (angle_between(next, q[j]) > limit(j)) break;
        m = next;
      }
      const size_t len = j - i, half = len / 2;
      bool still = len >= min_run;
      for (size_t k = i; still && k < j; ++k) still = angle_between(m, q[k]) <= limit(k);
      still = still && angle_between(mean(std::span(q).subspan(i, half)), mean(std::span(q).subspan(i + half, len - half))) <
                           0.5f * limit(i);
      if (!still) {
        ++i;
        continue;
      }
      for (size_t k = i; k < j; ++k) {  // blend over the run's first and last frames
        const float w = std::min(1.0f, static_cast<float>(std::min(k - i, j - 1 - k) + 1) / (kBlend + 1));
        const Quat r = aligned(q[k], m);
        a.local[k][b] = normalize(Quat{(1 - w) * r.w + w * m.w, (1 - w) * r.x + w * m.x, (1 - w) * r.y + w * m.y,
                                       (1 - w) * r.z + w * m.z});
      }
      i = j;
    }
  }
}

float median_error_pct(const BodyAnim& anim, const Camera& cam, std::span<const FrameView> views) {
  std::vector<float> all;
  for (size_t f = 0; f < anim.local.size(); ++f) {
    const auto e = joint_errors_pct(forward_kinematics(anim.skel, anim.root[f], anim.local[f]), cam, views[f]);
    all.insert(all.end(), e.begin(), e.end());
  }
  if (all.empty()) return 0;
  const auto mid = all.begin() + static_cast<std::ptrdiff_t>(all.size() / 2);
  std::nth_element(all.begin(), mid, all.end());
  return *mid;
}

namespace {

constexpr float kJitterRise = 0.10f, kJitterFloorDeg = 0.1f, kSkateRiseM = 0.002f;

BodyAnim shot_of(const BodyAnim& a, FrameRange r) {
  const auto from = static_cast<std::ptrdiff_t>(r.first), to = static_cast<std::ptrdiff_t>(r.last) + 1;
  BodyAnim s;
  s.rate_hz = a.rate_hz;
  s.skel = a.skel;
  s.root.assign(a.root.begin() + from, a.root.begin() + to);
  s.local.assign(a.local.begin() + from, a.local.begin() + to);
  s.confidence.assign(a.confidence.begin() + from, a.confidence.begin() + to);
  return s;
}

ShotQuality quality(const BodyAnim& shot, const Contacts& contacts, const Camera& cam, std::span<const FrameView> views) {
  const SolveMetrics m = measure({shot, contacts, false, {}});
  return {median_error_pct(shot, cam, views), m.jitter_p95_deg, m.foot_skate_m, m.flips};
}

std::vector<FrameRange> shots_of(const BodyAnim& a) {
  std::vector<FrameRange> out{{0, a.local.size() - 1}};
  for (int c : a.cuts) {
    const auto first = static_cast<size_t>(c);
    if (first <= out.back().first || first >= a.local.size()) continue;
    out.back().last = first - 1;
    out.push_back({first, a.local.size() - 1});
  }
  return out;
}

std::string failed_limits(const ShotQuality& before, const ShotQuality& after) {
  char s[160];
  std::snprintf(s, sizeof s, "no better: 2D error %.2f to %.2f%%, jitter %.2f to %.2f deg, foot slide %.1f to %.1f mm, flips %d to %d", before.err_pct,
                after.err_pct, before.jitter_p95_deg, after.jitter_p95_deg, before.skate_m * 1000, after.skate_m * 1000, before.flips, after.flips);
  return s;
}

// Refines one shot of `anim` in place when that makes it better; the text says why not. An error only on cancel.
Result<std::string> refine_in_place(BodyAnim& anim, const Contacts& contacts, const Camera& cam, std::span<const FrameView> views,
                                    FrameRange shot, float height_m, const SolveHooks& hooks) {
  auto refined = refine_shot(anim, contacts, cam, views, shot, hooks);
  if (!refined && refined.error().code == Errc::cancelled) return std::unexpected(refined.error());
  if (!refined) return refined.error().message;
  const auto from = static_cast<std::ptrdiff_t>(shot.first);
  const Contacts planted(contacts.begin() + from, contacts.begin() + from + static_cast<std::ptrdiff_t>(shot.size()));
  const BodyAnim after = lock_feet(*refined, planted, height_m);
  const auto seen = views.subspan(shot.first, shot.size());
  const ShotQuality was = quality(shot_of(anim, shot), planted, cam, seen), now = quality(after, planted, cam, seen);
  if (!keep_refined(was, now)) return failed_limits(was, now);
  std::copy(after.local.begin(), after.local.end(), anim.local.begin() + from);
  std::copy(after.root.begin(), after.root.end(), anim.root.begin() + from);
  return std::string();
}

// Refines every shot that gets better.
Result<RefineReport> refine_shots(BodyAnim& anim, const Contacts& contacts, std::span<const double> times,
                                  std::span<const std::optional<Pose2D>> track, std::span<const int> cuts, const SolveSettings& s) {
  const auto shots = shots_of(anim);
  RefineReport report{static_cast<int>(shots.size()), 0, ""};
  if (s.hooks.cancel && *s.hooks.cancel) return std::unexpected(make_error(Errc::cancelled, "bake cancelled"));
  const auto cam = fit_camera(track);
  if (!cam) {
    report.note = cam.error().message;
    return report;
  }
  const auto views = observe(times, track, cuts, {anim.rate_hz, anim.start_s, anim.local.size()});
  const auto frames = static_cast<float>(anim.local.size());
  for (size_t i = 0; i < shots.size(); ++i) {
    SolveHooks share = s.hooks;
    share.from = static_cast<float>(shots[i].first) / frames;
    share.to = static_cast<float>(shots[i].last + 1) / frames;
    const auto why_not = refine_in_place(anim, contacts, *cam, views, shots[i], s.height_m, share);
    if (!why_not) return std::unexpected(why_not.error());
    if (why_not->empty()) ++report.kept;
    else report.note += (report.note.empty() ? "shot " : "; shot ") + std::to_string(i + 1) + " " + *why_not;
  }
  return report;
}

}  // namespace

Result<SolvedClip> solve_clip(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              std::span<const int> cuts, const SolveSettings& s) {
  auto lifted = learned_lift(times, track, cuts, s.height_m);
  if (!lifted) return std::unexpected(lifted.error());
  auto anim = solve_rotations(*lifted, s.height_m);
  if (!anim) return std::unexpected(anim.error());
  hold_still_bones(*anim, s.hold_deg);
  Contacts contacts = detect_contacts(*anim, s.height_m, s.contact_overrides);
  if (!s.full_body)
    for (size_t f = 0; f < contacts.size(); ++f) {
      if (!seen(*anim, f, LeftFoot) || !seen(*anim, f, LeftToes)) contacts[f] &= ~1u;
      if (!seen(*anim, f, RightFoot) || !seen(*anim, f, RightToes)) contacts[f] &= ~2u;
    }
  for (const auto& o : s.contact_overrides)  // the user's "Plant" wins over unseen feet
    for (size_t f = o.first; o.planted && f <= o.last && f < contacts.size(); ++f) contacts[f] |= 1u << static_cast<int>(o.foot);
  BodyAnim locked = lock_feet(*anim, contacts, s.height_m);
  RefineReport report;
  if (s.refine) {
    auto r = refine_shots(locked, contacts, times, track, cuts, s);
    if (!r) return std::unexpected(r.error());
    report = std::move(*r);
  }
  if (!s.full_body) rest_unseen_bones(locked);
  return SolvedClip{std::move(locked), std::move(contacts), camera_moving(track, cuts), std::move(report)};
}

bool keep_refined(const ShotQuality& before, const ShotQuality& after) {
  return after.err_pct < before.err_pct &&
         after.jitter_p95_deg <= before.jitter_p95_deg + std::max(kJitterRise * before.jitter_p95_deg, kJitterFloorDeg) &&
         after.skate_m <= before.skate_m + kSkateRiseM && after.flips <= before.flips;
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
