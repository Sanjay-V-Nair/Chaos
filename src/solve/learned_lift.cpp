#include "solve/learned_lift.h"

#include "solve/filter.h"
#include "solve/skeleton.h"

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

// Halpe-26 index → MHR-70 index; -1: derived (17 head top, 19 hip centre).
constexpr std::array<int, kHalpeCount> kHalpeToMhr{0,  1,  2,  3,  4,  5,  6,  7,  8,  62, 41, 9,  10,
                                                   11, 12, 13, 14, -1, 69, -1, 15, 18, 16, 19, 17, 20};
// Extra points carried with the Halpe ones: left/right olecranon (63/64), left/right cubital fossa (65/66).
constexpr int kPoints = kHalpeCount + 4;
constexpr std::array<int, 4> kExtraMhr{63, 64, 65, 66};
constexpr float kBoneJump = 1.15f;
constexpr float kMaxSpeed = 12.0f, kMaxEndSpeed = 20.0f;  // m/s
constexpr float kHeadTopOverEar = 1.6f;                    // neck→head top, in neck→ear-midpoint lengths

using Points = std::array<Vec3, kPoints>;
using PointScores = std::array<float, kPoints>;

Vec3 lerp(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
bool is_end(int j) { return j == 9 || j == 10 || j == 15 || j == 16 || (j >= 20 && j < kHalpeCount); }
int parent_of(int j) { return j < kHalpeCount ? kHalpeParents[j] : (j % 2 == 0 ? 7 : 8); }  // extras hang off the elbows

float median(std::vector<float> v) {
  if (v.empty()) return 0;
  const size_t k = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + k, v.end());
  return v[k];
}

Points to_world(const Pose2D& p) {
  const auto w = [&](int m) { return Vec3{p.kp3d[m].x, -p.kp3d[m].y, -p.kp3d[m].z}; };
  Points h{};
  for (int j = 0; j < kHalpeCount; ++j)
    if (kHalpeToMhr[j] >= 0) h[j] = w(kHalpeToMhr[j]);
  for (int e = 0; e < 4; ++e) h[kHalpeCount + e] = w(kExtraMhr[e]);
  h[19] = lerp(h[11], h[12], 0.5f);
  h[17] = h[18] + (lerp(h[3], h[4], 0.5f) - h[18]) * kHeadTopOverEar;
  return h;
}

// Bone heads from Halpe points, as the 2D chain placed them: spine on the hip→neck line, clavicles on the
// neck→upper-arm line.
std::array<Vec3, kBoneCount> bone_heads(const Points& h, const Skeleton& skel) {
  std::array<Vec3, kBoneCount> p{};
  for (int b = 0; b < kBoneCount; ++b)
    if (kBoneFromHalpe[b] >= 0) p[b] = h[kBoneFromHalpe[b]];
  const Vec3 hip = p[Hips], neck = p[Neck];
  p[Spine] = lerp(hip, neck, 0.25f);
  p[Chest] = lerp(hip, neck, 0.55f);
  p[UpperChest] = lerp(hip, neck, 0.80f);
  const float clavicle = std::fabs(skel.offsets[LeftShoulder].x) /
                         (std::fabs(skel.offsets[LeftShoulder].x) + std::fabs(skel.offsets[LeftUpperArm].x));
  p[LeftShoulder] = lerp(neck, p[LeftUpperArm], clavicle);
  p[RightShoulder] = lerp(neck, p[RightUpperArm], clavicle);
  p[Head] = lerp(neck, h[17], 0.052f / (0.052f + kHeadTopFraction));
  return p;
}

// Reject outliers and fill every joint of frames [a, b) linearly in time; frames with no 3D count as gaps.
// Returns false when the shot has no 3D at all.
bool clean_shot(std::span<const double> t, std::vector<Points>& pts, std::vector<PointScores>& score,
                const std::vector<PointScores>& seen,
                const std::vector<bool>& has, size_t a, size_t b) {
  std::vector<std::array<bool, kPoints>> good(b - a);
  bool any = false;
  for (size_t f = a; f < b; ++f) {
    good[f - a].fill(has[f]);
    any = any || has[f];
  }
  if (!any) return false;
  for (int j = 0; j < kPoints; ++j) {
    const int parent = parent_of(j);
    if (parent >= 0) {
      std::vector<float> lens;
      for (size_t f = a; f < b; ++f)
        if (has[f]) lens.push_back(length(pts[f][j] - pts[f][parent]));
      const float limit = kBoneJump * median(lens);
      for (size_t f = a; f < b; ++f)
        if (has[f] && length(pts[f][j] - pts[f][parent]) > limit) good[f - a][j] = false;
    }
    const float max_speed = is_end(j) ? kMaxEndSpeed : kMaxSpeed;
    std::optional<size_t> last;
    for (size_t f = a; f < b; ++f) {
      if (!good[f - a][j]) continue;
      if (last && length(pts[f][j] - pts[*last][j]) > max_speed * static_cast<float>(t[f] - t[*last])) {
        good[f - a][j] = false;
        continue;
      }
      last = f;
    }
    // A joint rejected everywhere keeps its raw values rather than vanishing.
    if (std::none_of(good.begin(), good.end(), [&](const auto& g) { return g[j]; }))
      for (size_t f = a; f < b; ++f) good[f - a][j] = has[f];
    std::optional<size_t> prev;
    for (size_t f = a; f < b; ++f) {
      if (!good[f - a][j]) continue;
      const size_t from = prev ? *prev + 1 : a;
      for (size_t g = from; g < f; ++g) {
        const double span = prev ? t[f] - t[*prev] : 0.0;  // duplicate or backwards times: no slope
        const float u = span > 0 ? static_cast<float>(std::clamp((t[g] - t[*prev]) / span, 0.0, 1.0)) : 1.0f;
        pts[g][j] = prev ? lerp(pts[*prev][j], pts[f][j], u) : pts[f][j];
        score[g][j] = kFilledScore;
      }
      score[f][j] = seen[f][j];
      prev = f;
    }
    for (size_t g = *prev + 1; g < b; ++g) {
      pts[g][j] = pts[*prev][j];
      score[g][j] = kFilledScore;
    }
  }
  return true;
}

// Standing height of a Halpe pose along its chains: ankle→knee→hip, hip centre→neck→head top.
float chain_height(const Points& h) {
  const float shin = (length(h[15] - h[13]) + length(h[16] - h[14])) / 2;
  const float thigh = (length(h[13] - h[11]) + length(h[14] - h[12])) / 2;
  return shin + thigh + length(h[18] - h[19]) + length(h[17] - h[18]);
}

}  // namespace

double bake_rate(std::span<const double> times) {
  if (times.size() < 2) return 30;
  std::vector<float> dts;
  for (size_t i = 1; i < times.size(); ++i) dts.push_back(static_cast<float>(times[i] - times[i - 1]));
  const float dt = median(dts);
  return dt > 0 ? std::clamp(std::round(1.0 / dt), 24.0, 60.0) : 30.0;
}

Result<Lifted3D> learned_lift(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              std::span<const int> cuts, float height_m) {
  const size_t n = times.size();
  if (track.size() != n) return std::unexpected(make_error(Errc::invalid_argument, "times and track sizes differ"));
  if (!(height_m > 0)) return std::unexpected(make_error(Errc::invalid_argument, "height must be positive"));

  std::vector<Points> pts(n);
  std::vector<PointScores> score(n), seen(n);
  std::vector<bool> has(n);
  for (size_t f = 0; f < n; ++f) {
    has[f] = track[f] && track[f]->has_3d;
    if (!has[f]) continue;
    pts[f] = to_world(*track[f]);
    // How well the joint is seen in the image (the 3D point exists even when it is a guess).
    for (int j = 0; j < kPoints; ++j) seen[f][j] = track[f]->kp[j < kHalpeCount ? j : 7 + j % 2].score;
  }
  if (std::find(has.begin(), has.end(), true) == has.end())
    return std::unexpected(make_error(Errc::no_subject, "no frame has a 3D pose of the subject"));

  // Shot boundaries in source frames; a shot with no 3D at all holds the nearest cleaned shot's edge pose.
  std::vector<size_t> bounds{0};
  for (int c : cuts)
    if (c > 0 && static_cast<size_t>(c) < n && static_cast<size_t>(c) > bounds.back()) bounds.push_back(c);
  bounds.push_back(n);
  std::vector<bool> clean(bounds.size() - 1);
  for (size_t s = 0; s + 1 < bounds.size(); ++s) clean[s] = clean_shot(times, pts, score, seen, has, bounds[s], bounds[s + 1]);
  for (size_t s = 0; s + 1 < bounds.size(); ++s) {
    if (clean[s]) continue;
    const auto donor = std::find(clean.begin(), clean.end(), true) - clean.begin();
    const size_t src = static_cast<size_t>(donor) < s ? bounds[s] - 1 : bounds[donor];
    for (size_t f = bounds[s]; f < bounds[s + 1]; ++f) {
      pts[f] = pts[src];
      score[f].fill(0);
    }
  }

  // Per-shot placement: first frame's hip centre over the origin, lowest point of the shot on y = 0.
  for (size_t s = 0; s + 1 < bounds.size(); ++s) {
    const size_t a = bounds[s], b = bounds[s + 1];
    // Lowest point of any kind: the feet when upright, head or hands when inverted (never below the floor).
    float floor = pts[a][15].y;
    for (size_t f = a; f < b; ++f)
      for (int j = 0; j < kHalpeCount; ++j) floor = std::min(floor, pts[f][j].y);
    const Vec3 shift{-pts[a][19].x, -floor, -pts[a][19].z};
    for (size_t f = a; f < b; ++f)
      for (Vec3& p : pts[f]) p = p + shift;
  }

  // Resample to the bake rate, holding the last frame of a shot until the next shot starts.
  Lifted3D out;
  out.rate_hz = bake_rate(times);
  out.start_s = times[0];
  const double end = *std::max_element(times.begin(), times.end());
  const size_t m = static_cast<size_t>(std::floor((end - times[0]) * out.rate_hz + 1e-6)) + 1;
  std::vector<Points> rs(m);
  std::vector<PointScores> rscore(m);
  size_t i = 0, shot = 0;
  for (size_t k = 0; k < m; ++k) {
    const double tk = out.start_s + k / out.rate_hz;
    while (i + 1 < n && times[i + 1] <= tk) ++i;
    while (shot + 2 < bounds.size() && bounds[shot + 1] <= i) {
      ++shot;
      out.cuts.push_back(static_cast<int>(k));
    }
    const bool interp = i + 1 < n && i + 1 < bounds[shot + 1] && times[i + 1] > times[i];
    const float u = interp ? static_cast<float>(std::clamp((tk - times[i]) / (times[i + 1] - times[i]), 0.0, 1.0)) : 0.0f;
    for (int j = 0; j < kPoints; ++j) {
      rs[k][j] = interp ? lerp(pts[i][j], pts[i + 1][j], u) : pts[i][j];
      rscore[k][j] = interp ? std::min(score[i][j], score[i + 1][j]) : score[i][j];
    }
  }

  // Low-pass per shot.
  std::vector<size_t> rb{0};
  for (int c : out.cuts) rb.push_back(c);
  rb.push_back(m);
  for (size_t s = 0; s + 1 < rb.size(); ++s) {
    const size_t a = rb[s], b = rb[s + 1];
    std::vector<double> x(b - a);
    for (int j = 0; j < kPoints; ++j) {
      const double cutoff = is_end(j) ? kEndCutoffHz : kBodyCutoffHz;
      for (float Vec3::* axis : {&Vec3::x, &Vec3::y, &Vec3::z}) {
        for (size_t k = a; k < b; ++k) x[k - a] = rs[k][j].*axis;
        const auto y = butterworth_zero_lag(x, out.rate_hz, cutoff);
        for (size_t k = a; k < b; ++k) rs[k][j].*axis = static_cast<float>(y[k - a]);
      }
    }
  }

  // Scale to the requested height (the network's metric scale is close, not exact).
  const Skeleton skel = anthropometric_skeleton(height_m);
  const float ref = length(skel.offsets[LeftFoot]) + length(skel.offsets[LeftLowerLeg]) + length(skel.offsets[Spine]) +
                    length(skel.offsets[Chest]) + length(skel.offsets[UpperChest]) + length(skel.offsets[Neck]) +
                    length(skel.offsets[Head]) + kHeadTopFraction * height_m;
  std::vector<float> heights;
  for (const Points& h : rs) heights.push_back(chain_height(h));
  const float measured = median(heights);
  const float scale = measured > 0 ? ref / measured : 1.0f;
  for (Points& h : rs)
    for (Vec3& p : h) p = p * scale;

  out.halpe.resize(m);
  out.halpe_score.resize(m);
  out.elbow_front.resize(m);
  out.joints.resize(m);
  out.confidence.resize(m);
  for (size_t k = 0; k < m; ++k) {
    std::copy_n(rs[k].begin(), kHalpeCount, out.halpe[k].begin());
    std::copy_n(rscore[k].begin(), kHalpeCount, out.halpe_score[k].begin());
    out.elbow_front[k] = {rs[k][kHalpeCount + 2] - rs[k][kHalpeCount], rs[k][kHalpeCount + 3] - rs[k][kHalpeCount + 1]};
    out.joints[k] = bone_heads(rs[k], skel);
    for (int b = 0; b < kBoneCount; ++b) {
      const int j = kBoneFromHalpe[b];
      out.confidence[k][b] = j >= 0 ? out.halpe_score[k][j] : std::min(out.halpe_score[k][18], out.halpe_score[k][19]);
    }
  }
  return out;
}

}  // namespace chaos
