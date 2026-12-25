#include "solve/rotations.h"

#include "solve/kinematics.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace chaos {

const std::array<JointLimit, kBoneCount> kJointLimits{{
    {180, 180}, {35, 20}, {35, 20}, {35, 20}, {45, 45}, {45, 60},  // Hips .. Head
    {25, 0},    {170, 90}, {150, 10}, {0, 0},                      // left arm
    {25, 0},    {170, 90}, {150, 10}, {0, 0},                      // right arm
    {120, 40},  {150, 10}, {60, 20},  {0, 0},                      // left leg
    {120, 40},  {150, 10}, {60, 20},  {0, 0},                      // right leg
}};

namespace {

constexpr float kMinScore = 0.3f;
constexpr float kStraightDeg = 10;
constexpr float kDeg = std::numbers::pi_v<float> / 180;

using Joints = std::array<Vec3, kBoneCount>;
using Halpe = std::array<Vec3, kHalpeCount>;
using Scores = std::array<float, kHalpeCount>;

bool limb(int b) {
  return (b >= LeftUpperArm && b <= LeftLowerArm) || (b >= RightUpperArm && b <= RightLowerArm) ||
         (b >= LeftUpperLeg && b <= LeftLowerLeg) || (b >= RightUpperLeg && b <= RightLowerLeg);
}

bool leaf(int b) { return b == LeftHand || b == RightHand || b == LeftToes || b == RightToes; }

// The joint each bone points at.
Vec3 aim(int b, const Joints& j, const Halpe& h) {
  switch (b) {
    case Hips: return j[Spine] - j[Hips];
    case Spine: return j[Chest] - j[Spine];
    case Chest: return j[UpperChest] - j[Chest];
    case UpperChest: return j[Neck] - j[UpperChest];
    case Neck: return j[Head] - j[Neck];
    case Head: return h[17] - j[Head];
    default: return j[b + 1] - j[b];  // limb bones: the next bone in the chain is the child
  }
}

std::optional<Vec3> plane_normal(Vec3 upper, Vec3 lower) {
  const Vec3 a = normalize(upper), b = normalize(lower);
  if (std::acos(std::clamp(dot(a, b), -1.0f, 1.0f)) < kStraightDeg * kDeg) return std::nullopt;
  return cross(a, b);
}

// Side from a direction that marks the limb's front, made perpendicular to the limb axis.
std::optional<Vec3> side_from_front(Vec3 axis, Vec3 front, bool front_first) {
  const Vec3 a = normalize(axis);
  const Vec3 f = front - a * dot(front, a);
  if (length(f) < 1e-4f) return std::nullopt;
  return front_first ? cross(f, a) : cross(a, f);
}

// The second axis that fixes each bone's twist; nullopt where it cannot be seen this frame. elbow: left/right
// elbow front (cubital fossa − olecranon) when known.
std::optional<Vec3> side(int b, const Joints& j, const Halpe& h, const Scores& s, float height_m,
                         const std::array<Vec3, 2>* elbow) {
  const Vec3 hips = j[RightUpperLeg] - j[LeftUpperLeg], shoulders = j[RightUpperArm] - j[LeftUpperArm];
  auto seen = [&](int k) { return s[k] >= kMinScore; };
  // Ears or toes closer than this overlap in the image (profile view): their difference is noise.
  auto apart = [&](int a, int c, float fraction) { return length(h[a] - h[c]) >= fraction * height_m; };
  switch (b) {
    case Hips:
    case Spine: return hips;
    case Chest: return normalize(hips) + normalize(shoulders);
    case UpperChest:
    case Neck: return shoulders;
    case Head:
      if (seen(3) && seen(4) && apart(3, 4, 0.03f)) return h[4] - h[3];
      if (seen(0)) return cross(h[0] - j[Head], aim(Head, j, h));
      return std::nullopt;
    case LeftShoulder:
    case RightShoulder: return j[Neck] - j[UpperChest];
    // Arms: the elbow front fixes twist even when the arm is straight; else the elbow's bend plane.
    case LeftUpperArm:
    case LeftLowerArm:
      if (auto e = elbow ? side_from_front(j[LeftLowerArm] - j[LeftUpperArm], (*elbow)[0], false) : std::nullopt) return e;
      return plane_normal(j[LeftLowerArm] - j[LeftUpperArm], j[LeftHand] - j[LeftLowerArm]);
    case RightUpperArm:
    case RightLowerArm:
      if (auto e = elbow ? side_from_front(j[RightLowerArm] - j[RightUpperArm], (*elbow)[1], false) : std::nullopt)
        return e;
      return plane_normal(j[RightLowerArm] - j[RightUpperArm], j[RightHand] - j[RightLowerArm]);
    // Legs: the knee's bend plane; a straight leg takes its front from the foot (big toe − heel).
    case LeftUpperLeg:
    case LeftLowerLeg:
      if (auto n = plane_normal(j[LeftLowerLeg] - j[LeftUpperLeg], j[LeftFoot] - j[LeftLowerLeg])) return n;
      if (!seen(20) || !seen(24)) return std::nullopt;
      return side_from_front(j[LeftLowerLeg] - j[LeftUpperLeg], h[20] - h[24], true);
    case RightUpperLeg:
    case RightLowerLeg:
      if (auto n = plane_normal(j[RightLowerLeg] - j[RightUpperLeg], j[RightFoot] - j[RightLowerLeg])) return n;
      if (!seen(21) || !seen(25)) return std::nullopt;
      return side_from_front(j[RightLowerLeg] - j[RightUpperLeg], h[21] - h[25], true);
    case LeftFoot: return seen(20) && seen(22) && apart(20, 22, 0.01f) ? std::optional(h[22] - h[20]) : std::nullopt;
    case RightFoot: return seen(21) && seen(23) && apart(21, 23, 0.01f) ? std::optional(h[21] - h[23]) : std::nullopt;
    default: return std::nullopt;
  }
}

// Side vectors in the bind T-pose, matching the rules above (left = +X, elbows and knees flex forward/back).
Vec3 bind_side(int b) {
  switch (b) {
    case LeftShoulder:
    case RightShoulder: return {0, 1, 0};
    case LeftUpperArm:
    case LeftLowerArm: return {0, -1, 0};
    case RightUpperArm:
    case RightLowerArm: return {0, 1, 0};
    case LeftUpperLeg:
    case LeftLowerLeg:
    case RightUpperLeg:
    case RightLowerLeg:
    case LeftFoot:
    case RightFoot: return {1, 0, 0};
    default: return {-1, 0, 0};  // right minus left
  }
}

Quat clamp_limits(Quat local, Vec3 axis, JointLimit lim) {
  if (lim.swing_deg >= 180 && lim.twist_deg >= 180) return local;
  auto [swing, twist] = swing_twist(local, axis);
  const float swing_angle = angle_between(Quat{}, swing);
  if (swing_angle > lim.swing_deg * kDeg) swing = axis_angle({swing.x, swing.y, swing.z}, lim.swing_deg * kDeg);
  const float signed_twist = 2 * std::atan2(dot({twist.x, twist.y, twist.z}, normalize(axis)), twist.w);
  const float t = std::clamp(std::remainder(signed_twist, 2 * std::numbers::pi_v<float>), -lim.twist_deg * kDeg,
                             lim.twist_deg * kDeg);
  return normalize(swing * axis_angle(axis, t));
}

float median(std::vector<float> v) {
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  return v[mid];
}

Skeleton median_skeleton(const Lifted3D& l, float height_m) {
  const Skeleton table = anthropometric_skeleton(height_m);
  Skeleton s = table;
  for (int b = 1; b < kBoneCount; ++b) {
    const int p = kBoneParents[b];
    std::vector<float> lens;
    for (size_t f = 0; f < l.joints.size(); ++f)
      if (l.confidence[f][b] >= kMinScore && l.confidence[f][p] >= kMinScore)
        lens.push_back(length(l.joints[f][b] - l.joints[f][p]));
    if (!lens.empty()) s.offsets[b] = normalize(table.offsets[b]) * median(lens);
  }
  // Rescale so the bind pose stands height_m tall (toes on the floor to the top of the head).
  const std::array<Quat, kBoneCount> id{};
  const auto p = forward_kinematics(s, {0, 0, 0}, id);
  const float span = p[Head].y + kHeadTopFraction * height_m - std::min(p[LeftToes].y, p[RightToes].y);
  const float k = span > 0 ? height_m / span : 1.0f;
  for (int b = 1; b < kBoneCount; ++b) s.offsets[b] = s.offsets[b] * k;
  const auto q = forward_kinematics(s, {0, 0, 0}, id);
  s.offsets[Hips] = {0, -std::min(q[LeftToes].y, q[RightToes].y), 0};
  return s;
}

}  // namespace

Result<BodyAnim> solve_rotations(const Lifted3D& l, float height_m) {
  if (l.joints.empty()) return std::unexpected(make_error(Errc::no_subject, "nothing to solve"));
  if (l.halpe.size() != l.joints.size() || l.halpe_score.size() != l.joints.size() ||
      l.confidence.size() != l.joints.size() || (!l.elbow_front.empty() && l.elbow_front.size() != l.joints.size()))
    return std::unexpected(make_error(Errc::invalid_argument, "lifted clip arrays differ in length"));

  BodyAnim out;
  out.rate_hz = l.rate_hz;
  out.start_s = l.start_s;
  out.skel = median_skeleton(l, height_m);
  out.confidence = l.confidence;
  out.cuts = l.cuts;

  // Bind aims and the bind-pose Halpe head top, from the anthropometric T-pose.
  const Skeleton bind = anthropometric_skeleton(height_m);
  const std::array<Quat, kBoneCount> id{};
  const Joints bj = forward_kinematics(bind, bind.offsets[Hips], id);
  Halpe bh{};
  bh[17] = bj[Head] + Vec3{0, kHeadTopFraction * height_m, 0};
  std::array<Vec3, kBoneCount> bind_aim{};
  for (int b = 0; b < kBoneCount; ++b)
    if (!leaf(b)) bind_aim[b] = normalize(aim(b, bj, bh));

  std::array<std::optional<Vec3>, kBoneCount> last_side{};
  for (size_t f = 0; f < l.joints.size(); ++f) {
    if (std::find(l.cuts.begin(), l.cuts.end(), static_cast<int>(f)) != l.cuts.end()) last_side.fill(std::nullopt);
    const Joints& j = l.joints[f];
    std::array<Quat, kBoneCount> local{}, world{};
    for (int b = 0; b < kBoneCount; ++b) {
      const int p = kBoneParents[b];
      const Quat parent = p < 0 ? Quat{} : world[p];
      if (leaf(b)) {
        world[b] = parent;
        continue;
      }
      const Vec3 a = aim(b, j, l.halpe[f]);
      std::optional<Vec3> sd =
          side(b, j, l.halpe[f], l.halpe_score[f], height_m, l.elbow_front.empty() ? nullptr : &l.elbow_front[f]);
      // Reference: the previous frame's side; on the first frame a limb uses its bind side carried by the
      // limb's own swing (the parent's frame says nothing about which way a hanging elbow points).
      const Vec3 reference = last_side[b] ? *last_side[b]
                             : limb(b)    ? rotate(parent * from_to(bind_aim[b], rotate(conjugate(parent), a)), bind_side(b))
                                          : rotate(parent, bind_side(b));
      if (!sd) sd = reference;
      // A side vector never turns more than 90° in one frame: a sign flip is noise (a near-straight limb bent the
      // other way) or a left/right label swap, so keep it continuous.
      if ((last_side[b] || limb(b)) && dot(*sd, reference) < 0) sd = *sd * -1.0f;
      last_side[b] = sd;
      const Quat target = look_rotation(a, *sd, bind_aim[b], bind_side(b));
      local[b] = clamp_limits(normalize(conjugate(parent) * target), bind_aim[b], kJointLimits[b]);
      world[b] = normalize(parent * local[b]);
    }
    out.local.push_back(local);
    out.root.push_back(j[Hips]);
  }
  return out;
}

void clamp_to_limits(BodyAnim& anim) {
  for (int b = 0; b < kBoneCount; ++b) {
    if (leaf(b)) continue;
    const Vec3 axis = b == Head ? Vec3{0, 1, 0} : normalize(anim.skel.offsets[b == Hips ? Spine : b + 1]);
    for (auto& local : anim.local) local[b] = clamp_limits(local[b], axis, kJointLimits[b]);
  }
}

}  // namespace chaos
