#include "pose2d/subject_track.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace chaos {

float iou(const std::array<float, 4>& a, const std::array<float, 4>& b) {
  const float iw = std::max(0.0f, std::min(a[2], b[2]) - std::max(a[0], b[0]));
  const float ih = std::max(0.0f, std::min(a[3], b[3]) - std::max(a[1], b[1]));
  const float inter = iw * ih;
  const float uni = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter;
  return uni > 0 ? inter / uni : 0.0f;
}

namespace {

constexpr float kMinIou = 0.3f;

// MHR-70 body keypoints used for pose matching: nose, shoulders, elbows, wrists, hips, knees, ankles.
constexpr std::array<int, 13> kBodyKp{0, 5, 6, 7, 8, 62, 41, 9, 10, 11, 12, 13, 14};
// Bones (MHR-70 index pairs) for the proportion profile: upper/lower arms, thighs, shins, shoulder and hip width.
constexpr std::array<std::array<int, 2>, 10> kBones{
    {{5, 7}, {7, 62}, {6, 8}, {8, 41}, {9, 11}, {11, 13}, {10, 12}, {12, 14}, {5, 6}, {9, 10}}};
constexpr float kMaxProfileDistance = 0.1f;
constexpr float kNo3dPenalty = 0.5f;  // a box without 3D cannot show it is the same body

Vec3 sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
float norm(const Vec3& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
Vec3 mid_hip(const Pose2D& p) {
  return {(p.kp3d[9].x + p.kp3d[10].x) / 2, (p.kp3d[9].y + p.kp3d[10].y) / 2, (p.kp3d[9].z + p.kp3d[10].z) / 2};
}

// Mean distance of root-relative body keypoints, in torso lengths of `a`; 0 when either pose has no 3D.
float pose_distance(const Pose2D& a, const Pose2D& b) {
  if (!a.has_3d || !b.has_3d) return 0;
  const Vec3 ra = mid_hip(a), rb = mid_hip(b);
  const float torso = std::max(1e-3f, norm(sub(a.kp3d[69], ra)));
  float sum = 0;
  for (int k : kBodyKp) sum += norm(sub(sub(a.kp3d[k], ra), sub(b.kp3d[k], rb)));
  return sum / kBodyKp.size() / torso;
}

// Bone lengths divided by their sum: independent of camera angle and distance.
std::array<float, kBones.size()> profile(const Pose2D& p) {
  std::array<float, kBones.size()> out{};
  float total = 0;
  for (size_t i = 0; i < kBones.size(); ++i) total += out[i] = norm(sub(p.kp3d[kBones[i][0]], p.kp3d[kBones[i][1]]));
  for (float& v : out) v /= std::max(total, 1e-6f);
  return out;
}

float profile_distance(const Pose2D& a, const Pose2D& b) {
  const auto pa = profile(a), pb = profile(b);
  float d = 0;
  for (size_t i = 0; i < pa.size(); ++i) d += std::fabs(pa[i] - pb[i]);
  return d;
}

// Within a shot: best IoU minus pose distance among boxes with IoU >= kMinIou. last3d: the latest match that had
// 3D; boxes without 3D pay kNo3dPenalty when it exists.
std::optional<Pose2D> match_in_shot(const FrameDetections& dets, const Pose2D& last, const std::optional<Pose2D>& last3d) {
  const Pose2D* best = nullptr;
  float best_score = -1e9f;
  for (const Pose2D& p : dets) {
    const float v = iou(p.box, last.box);
    if (v < kMinIou) continue;
    const float score = v - (!last3d ? 0.0f : p.has_3d ? pose_distance(*last3d, p) : kNo3dPenalty);
    if (score > best_score) {
      best_score = score;
      best = &p;
    }
  }
  return best ? std::optional<Pose2D>(*best) : std::nullopt;
}

// Across a cut: closest body proportions, boxes ignored. Needs 3D on both sides.
std::optional<Pose2D> match_across_cut(const FrameDetections& dets, const Pose2D& last) {
  if (!last.has_3d) return std::nullopt;
  const Pose2D* best = nullptr;
  float best_d = kMaxProfileDistance;
  for (const Pose2D& p : dets) {
    if (!p.has_3d) continue;
    const float d = profile_distance(last, p);
    if (d < best_d) {
      best_d = d;
      best = &p;
    }
  }
  return best ? std::optional<Pose2D>(*best) : std::nullopt;
}

}  // namespace

Pose2D rotate180(const Pose2D& p, int w, int h) {
  Pose2D r = p;
  const float W = static_cast<float>(w), H = static_cast<float>(h);
  r.box = {W - p.box[2], H - p.box[3], W - p.box[0], H - p.box[1]};
  for (Keypoint& k : r.kp) k = {W - k.x, H - k.y, k.score};
  return r;
}

bool upside_down(const Pose2D& p) { return p.kp[17].y > p.kp[19].y; }

void merge_detections(FrameDetections& into, const FrameDetections& more) {
  for (const Pose2D& m : more) {
    auto same = std::find_if(into.begin(), into.end(), [&](const Pose2D& p) { return iou(p.box, m.box) > 0.5f; });
    if (same == into.end()) into.push_back(m);
    else if (m.box_score > same->box_score) *same = m;
  }
  std::stable_sort(into.begin(), into.end(), [](const Pose2D& a, const Pose2D& b) { return a.box_score > b.box_score; });
}

Result<std::vector<std::optional<Pose2D>>> track_subject(std::span<const FrameDetections> frames, SubjectChoice choice,
                                                         std::span<const int> cuts) {
  if (choice.frame >= frames.size() || choice.index >= frames[choice.frame].size())
    return std::unexpected(make_error(Errc::invalid_argument, "subject choice is outside the clip"));

  std::vector<std::optional<Pose2D>> track(frames.size());
  track[choice.frame] = frames[choice.frame][choice.index];

  const auto is_cut = [&](long f) { return std::find(cuts.begin(), cuts.end(), f) != cuts.end(); };
  auto walk = [&](long from, long to, long step) {
    Pose2D last = *track[choice.frame];
    std::optional<Pose2D> last3d;
    if (last.has_3d) last3d = last;
    bool across = false;  // stays set until the subject is found in the new shot
    for (long f = from; f != to; f += step) {
      // Forward, frame f starts a new shot; backward, frame f ends the shot before the cut at f + 1.
      across = across || (step > 0 ? is_cut(f) : is_cut(f + 1));
      track[f] = across ? (last3d ? match_across_cut(frames[f], *last3d) : std::nullopt)
                        : match_in_shot(frames[f], last, last3d);
      if (track[f]) {
        last = *track[f];
        if (last.has_3d) last3d = last;
        across = false;
      }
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
