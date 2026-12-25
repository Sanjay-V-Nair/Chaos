#include "solve/score.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace chaos {
namespace {

using Joints = std::array<Vec3, kBoneCount>;
using Mat4 = std::array<std::array<double, 4>, 4>;

constexpr float kToDeg = 180 / std::numbers::pi_v<float>;
constexpr float kHoldRadiusM = 0.01f;

// Limbs and hinges as positions in kScoredBones.
struct Limb {
  size_t from, to;
};
constexpr std::array<Limb, 8> kLimbs{{{0, 1}, {1, 2}, {3, 4}, {4, 5}, {6, 7}, {7, 8}, {10, 11}, {11, 12}}};
constexpr std::array<size_t, 4> kHinges{1, 4, 7, 11};  // the joint in the middle of each arm and leg

float angle_deg(Vec3 a, Vec3 b) { return std::acos(std::clamp(dot(normalize(a), normalize(b)), -1.0f, 1.0f)) * kToDeg; }

float match_of(float value, float zero_at) { return std::clamp(100 * (1 - value / zero_at), 0.0f, 100.0f); }

int seen_count(const FrameView& v) {
  return static_cast<int>(std::ranges::count_if(v.joints, [](const SeenJoint& s) { return s.score > 0; }));
}

// Horizontal distance of each planted ankle from where its run started, metres; 0 for a free foot.
std::vector<std::array<float, 2>> foot_slides(std::span<const PosedFrame> frames, const Contacts& contacts,
                                              std::span<const int> cuts) {
  std::vector<std::array<float, 2>> out(frames.size());
  std::array<Vec3, 2> start{};
  for (size_t f = 0; f < frames.size() && f < contacts.size(); ++f) {
    const bool cut = std::ranges::binary_search(cuts, static_cast<int>(f));
    for (int s = 0; s < 2; ++s) {
      const int bone = s ? RightFoot : LeftFoot;
      if (!(contacts[f] & (1u << s)) || !frames[f].mapped[bone]) continue;
      const Vec3 at = frames[f].joints[bone];
      if (f == 0 || cut || !(contacts[f - 1] & (1u << s))) start[s] = at;
      out[f][s] = std::hypot(at.x - start[s].x, at.z - start[s].z);
    }
  }
  return out;
}

Mat4 squared(const Mat4& m) {
  Mat4 r{};
  double norm = 0;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) {
      for (int k = 0; k < 4; ++k) r[i][j] += m[i][k] * m[k][j];
      norm = std::max(norm, std::fabs(r[i][j]));
    }
  for (auto& row : r)
    for (double& x : row) x /= norm > 0 ? norm : 1;
  return r;
}

// Eigenvector of the largest eigenvalue: shift so it also has the largest magnitude, then square until it dominates.
Quat dominant(Mat4 n) {
  double shift = 0;
  for (const auto& row : n)
    for (double x : row) shift += std::fabs(x);
  for (int i = 0; i < 4; ++i) n[i][i] += shift;
  for (int it = 0; it < 24; ++it) n = squared(n);
  int best = 0;
  for (int i = 1; i < 4; ++i)
    if (n[i][i] > n[best][best]) best = i;
  return normalize(Quat{static_cast<float>(n[0][best]), static_cast<float>(n[1][best]), static_cast<float>(n[2][best]),
                        static_cast<float>(n[3][best])});
}

// Mean distance (metres) after moving `from` onto `to` by the best scale, turn and offset (Horn 1987).
float procrustes_error(std::span<const Vec3> from, std::span<const Vec3> to) {
  const float n = static_cast<float>(from.size());
  Vec3 ca{}, cb{};
  for (size_t i = 0; i < from.size(); ++i) ca = ca + from[i] * (1 / n), cb = cb + to[i] * (1 / n);
  double s[3][3]{}, spread = 0;
  for (size_t i = 0; i < from.size(); ++i) {
    const Vec3 a = from[i] - ca, b = to[i] - cb;
    const double av[3] = {a.x, a.y, a.z}, bv[3] = {b.x, b.y, b.z};
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) s[r][c] += av[r] * bv[c];
    spread += dot(a, a);
  }
  const Quat q = dominant({{{s[0][0] + s[1][1] + s[2][2], s[1][2] - s[2][1], s[2][0] - s[0][2], s[0][1] - s[1][0]},
                            {s[1][2] - s[2][1], s[0][0] - s[1][1] - s[2][2], s[0][1] + s[1][0], s[2][0] + s[0][2]},
                            {s[2][0] - s[0][2], s[0][1] + s[1][0], s[1][1] - s[0][0] - s[2][2], s[1][2] + s[2][1]},
                            {s[0][1] - s[1][0], s[2][0] + s[0][2], s[1][2] + s[2][1], s[2][2] - s[0][0] - s[1][1]}}});
  float along = 0;
  for (size_t i = 0; i < from.size(); ++i) along += dot(rotate(q, from[i] - ca), to[i] - cb);
  const float scale = spread > 0 ? along / static_cast<float>(spread) : 1;
  float sum = 0;
  for (size_t i = 0; i < from.size(); ++i) sum += length(rotate(q, from[i] - ca) * scale - (to[i] - cb));
  return sum / n;
}

float position_cm(const Joints& j, const FrameView& v) {
  std::vector<Vec3> net, solved;
  for (size_t i = 0; i < v.joints.size(); ++i) {
    if (v.joints[i].score <= 0) continue;
    net.push_back(v.joints[i].net);
    solved.push_back(j[kScoredBones[i]]);
  }
  return 100 * procrustes_error(net, solved);
}

float mean_or_unknown(float sum, int n) { return n ? sum / static_cast<float>(n) : -1; }

float limb_direction_deg(const Joints& j, const FrameView& v) {
  float sum = 0;
  int n = 0;
  for (const auto [a, b] : kLimbs) {
    if (v.joints[a].score <= 0 || v.joints[b].score <= 0) continue;
    sum += angle_deg(j[kScoredBones[b]] - j[kScoredBones[a]], v.joints[b].net - v.joints[a].net), ++n;
  }
  return mean_or_unknown(sum, n);
}

float hinge_bend_deg(const Joints& j, const FrameView& v) {
  float sum = 0;
  int n = 0;
  for (const size_t m : kHinges) {
    if (v.joints[m - 1].score <= 0 || v.joints[m].score <= 0 || v.joints[m + 1].score <= 0) continue;
    const Vec3 p = j[kScoredBones[m - 1]], q = j[kScoredBones[m]], r = j[kScoredBones[m + 1]];
    const float solved = angle_deg(q - p, r - q);
    const float net = angle_deg(v.joints[m].net - v.joints[m - 1].net, v.joints[m + 1].net - v.joints[m].net);
    sum += std::fabs(solved - net), ++n;
  }
  return mean_or_unknown(sum, n);
}

std::optional<float> error_px(const Joints& j, const Camera& cam, const FrameView& v) {
  const auto t = fit_translation(cam, j, v);
  if (!t) return std::nullopt;
  double sum = 0;
  for (size_t i = 0; i < v.joints.size(); ++i) {
    if (v.joints[i].score <= 0) continue;
    const auto px = project(cam, j[kScoredBones[i]], *t);
    sum += std::hypot(px[0] - v.joints[i].u, px[1] - v.joints[i].v);
  }
  return static_cast<float>(sum / seen_count(v));
}

// Limb directions in the image; each limb weighs as much as the detected limb is long.
std::optional<float> image_direction_deg(const Joints& j, const Camera& cam, const FrameView& v) {
  const auto t = fit_translation(cam, j, v);
  if (!t) return std::nullopt;
  double sum = 0, weight = 0;
  for (const auto [a, b] : kLimbs) {
    const SeenJoint &from = v.joints[a], &to = v.joints[b];
    if (from.score <= 0 || to.score <= 0) continue;
    const auto p = project(cam, j[kScoredBones[a]], *t), q = project(cam, j[kScoredBones[b]], *t);
    const double du = to.u - from.u, dv = to.v - from.v, len = std::hypot(du, dv);
    const double turn = std::remainder(std::atan2(q[1] - p[1], q[0] - p[0]) - std::atan2(dv, du), 2 * std::numbers::pi);
    sum += len * std::fabs(turn) * kToDeg;
    weight += len;
  }
  if (!(weight > 0)) return std::nullopt;
  return static_cast<float>(sum / weight);
}

}  // namespace

std::vector<std::optional<VideoScore>> score_video(std::span<const PosedFrame> frames, const Contacts& contacts,
                                                   std::span<const int> cuts, const Camera& cam,
                                                   std::span<const FrameView> views) {
  const auto slides = foot_slides(frames, contacts, cuts);
  std::vector<std::optional<VideoScore>> out(frames.size());
  for (size_t f = 0; f < frames.size() && f < views.size(); ++f) {
    const FrameView& v = views[f];
    if (!(v.box_side > 0)) continue;
    const Joints& j = frames[f].joints;
    const auto err = error_px(j, cam, v);
    if (!err) continue;
    const float pct = 100 * *err / v.box_side;
    out[f] = VideoScore{match_of(pct, kZeroMatchErrPct), *err, pct, v.has_3d ? position_cm(j, v) : -1,
                        v.has_3d ? limb_direction_deg(j, v) : -1, v.has_3d ? hinge_bend_deg(j, v) : -1,
                        std::max(slides[f][0], slides[f][1]) <= kHoldRadiusM};
  }
  return out;
}

std::vector<std::optional<RigScore>> score_rig(std::span<const PosedFrame> frames, float metres_per_unit,
                                               const Contacts& contacts, std::span<const int> cuts, const Camera& cam,
                                               std::span<const FrameView> views) {
  std::vector<PosedFrame> sized(frames.begin(), frames.end());
  for (PosedFrame& p : sized)
    for (Vec3& j : p.joints) j = j * metres_per_unit;
  const auto slides = foot_slides(sized, contacts, cuts);
  std::vector<std::optional<RigScore>> out(frames.size());
  for (size_t f = 0; f < frames.size() && f < views.size(); ++f) {
    if (!(views[f].box_side > 0)) continue;
    FrameView v = views[f];
    for (size_t i = 0; i < v.joints.size(); ++i)
      if (!sized[f].mapped[kScoredBones[i]]) v.joints[i].score = 0;
    const auto dir = image_direction_deg(sized[f].joints, cam, v);
    if (!dir) continue;
    const float slide = 100 * std::max(slides[f][0], slides[f][1]);
    out[f] = RigScore{std::min(match_of(*dir, kZeroMatchDirDeg), match_of(slide, kZeroMatchSlideCm)), *dir, slide};
  }
  return out;
}

}  // namespace chaos
