#include "synthetic_motion.h"

#include "solve/kinematics.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>

namespace chaos::test {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// Leg flexion by θ: thigh forward, shin back, foot level.
void bend_leg(std::array<Quat, kBoneCount>& q, bool left, float theta) {
  q[left ? LeftUpperLeg : RightUpperLeg] = axis_angle({1, 0, 0}, -theta);
  q[left ? LeftLowerLeg : RightLowerLeg] = axis_angle({1, 0, 0}, 2 * theta);
  q[left ? LeftFoot : RightFoot] = axis_angle({1, 0, 0}, -theta);
}

std::array<Quat, kBoneCount> pose_at(Motion m, float t, float seconds) {
  std::array<Quat, kBoneCount> q{};
  switch (m) {
    case Motion::stand:
      break;
    case Motion::squat:
      for (bool left : {true, false}) bend_leg(q, left, 0.6f * (0.5f - 0.5f * std::cos(kPi * t)));
      break;
    case Motion::arm_raise: {
      const float phi = (kPi / 2) * std::min(1.0f, t / seconds);
      q[LeftUpperArm] = axis_angle({0, 1, 0}, -phi);  // +X arm swings toward +Z
      q[RightUpperArm] = axis_angle({0, 1, 0}, phi);
      break;
    }
    case Motion::turn_180:
      q[Hips] = axis_angle({0, 1, 0}, kPi * std::min(1.0f, t / seconds));
      break;
    case Motion::walk_in_place: {
      const float s = std::sin(2 * kPi * t);
      bend_leg(q, true, 0.5f * std::max(0.0f, s));
      bend_leg(q, false, 0.5f * std::max(0.0f, -s));
      break;
    }
    case Motion::jump: {
      const float crouch = t < 0.5f ? 0.4f * std::sin(kPi * t / 0.5f) : 0.0f;
      for (bool left : {true, false}) bend_leg(q, left, crouch);
      break;
    }
  }
  return q;
}

float jump_height(Motion m, float t) {
  if (m != Motion::jump || t < 0.5f || t > 1.0f) return 0;
  return 0.3f * std::sin(kPi * (t - 0.5f) / 0.5f);
}

}  // namespace

Synthetic make_motion(Motion m, double seconds, float h, float sigma_px, std::uint32_t seed) {
  Synthetic out;
  out.skel = anthropometric_skeleton(h);
  std::mt19937 rng(seed);
  std::normal_distribution<float> noise(0.0f, sigma_px);
  const int n = std::max(1, static_cast<int>(std::lround(seconds * 30)));
  for (int f = 0; f < n; ++f) {
    const float t = f / 30.0f;
    const auto q = pose_at(m, t, static_cast<float>(seconds));
    Vec3 root = out.skel.offsets[Hips];
    auto p = forward_kinematics(out.skel, root, q);
    const float sole = std::min({p[LeftToes].y, p[RightToes].y, p[LeftFoot].y - kAnkleHeightFraction * h,
                                 p[RightFoot].y - kAnkleHeightFraction * h});
    root.y += jump_height(m, t) - sole;
    p = forward_kinematics(out.skel, root, q);
    const auto w = world_rotations(q);

    std::array<Vec3, kHalpeCount> hp{};
    auto at = [&](Bone b, Vec3 local) { return p[b] + rotate(w[b], local * h); };
    hp[0] = at(Head, {0, 0.05f, 0.06f});
    hp[1] = at(Head, {0.018f, 0.07f, 0.05f});
    hp[2] = at(Head, {-0.018f, 0.07f, 0.05f});
    hp[3] = at(Head, {0.04f, 0.06f, 0});
    hp[4] = at(Head, {-0.04f, 0.06f, 0});
    hp[5] = p[LeftUpperArm];
    hp[6] = p[RightUpperArm];
    hp[7] = p[LeftLowerArm];
    hp[8] = p[RightLowerArm];
    hp[9] = p[LeftHand];
    hp[10] = p[RightHand];
    hp[11] = p[LeftUpperLeg];
    hp[12] = p[RightUpperLeg];
    hp[13] = p[LeftLowerLeg];
    hp[14] = p[RightLowerLeg];
    hp[15] = p[LeftFoot];
    hp[16] = p[RightFoot];
    hp[17] = at(Head, {0, kHeadTopFraction, 0});
    hp[18] = p[Neck];
    hp[19] = p[Hips];
    hp[20] = p[LeftToes];
    hp[21] = p[RightToes];
    hp[22] = at(LeftToes, {0.03f, 0, 0});  // small toes level with the big toe, lateral
    hp[23] = at(RightToes, {-0.03f, 0, 0});
    hp[24] = at(LeftFoot, {0, -kAnkleHeightFraction, -0.02f});
    hp[25] = at(RightFoot, {0, -kAnkleHeightFraction, -0.02f});

    Pose2D pose{};
    for (int j = 0; j < kHalpeCount; ++j)
      pose.kp[j] = {kOriginPx + kPxPerM * hp[j].x + noise(rng), kGroundPx - kPxPerM * hp[j].y + noise(rng), 0.9f};
    pose.box_score = 0.9f;
    pose.has_3d = true;
    for (int j = 0; j < kHalpeCount; ++j)
      if (kHalpeToMhr[j] >= 0)
        pose.kp3d[kHalpeToMhr[j]] = {hp[j].x + noise(rng) / kPxPerM, -hp[j].y + noise(rng) / kPxPerM,
                                     kCameraZ - hp[j].z + noise(rng) / kPxPerM};
    out.times.push_back(f / 30.0);
    out.track.push_back(pose);
    out.local.push_back(q);
    out.root.push_back(root);
    out.joints.push_back(p);
    out.halpe.push_back(hp);
  }
  return out;
}

void make_perspective(Synthetic& s, const Camera& cam, float sigma_px, std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> noise(0.0f, sigma_px > 0 ? sigma_px : 1.0f);
  for (size_t f = 0; f < s.track.size(); ++f) {
    Pose2D& pose = *s.track[f];
    pose.box = {1e9f, 1e9f, -1e9f, -1e9f};
    for (int j = 0; j < kHalpeCount; ++j) {
      const auto px = project(cam, s.halpe[f][j], {0, 0, kCameraZ});
      const float du = sigma_px > 0 ? noise(rng) : 0, dv = sigma_px > 0 ? noise(rng) : 0;
      pose.kp[j].x = static_cast<float>(px[0]) + du;
      pose.kp[j].y = static_cast<float>(px[1]) + dv;
      pose.box = {std::min(pose.box[0], pose.kp[j].x), std::min(pose.box[1], pose.kp[j].y),
                  std::max(pose.box[2], pose.kp[j].x), std::max(pose.box[3], pose.kp[j].y)};
    }
  }
}

}  // namespace chaos::test
