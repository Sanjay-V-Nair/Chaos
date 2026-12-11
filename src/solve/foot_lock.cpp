#include "solve/foot_lock.h"

#include "solve/kinematics.h"

#include <algorithm>
#include <cmath>
#include <span>

namespace chaos {
namespace {

struct Leg {
  int bit;
  Bone upper, lower, foot, toe;
};
constexpr Leg kLegs[] = {{0, LeftUpperLeg, LeftLowerLeg, LeftFoot, LeftToes},
                         {1, RightUpperLeg, RightLowerLeg, RightFoot, RightToes}};

bool planted(const Contacts& c, size_t f, int bit) { return f < c.size() && ((c[f] >> bit) & 1); }

struct Run {
  size_t first, last;
};

bool is_cut(std::span<const int> cuts, size_t f) {
  return std::find(cuts.begin(), cuts.end(), static_cast<int>(f)) != cuts.end();
}

// Shot [first, last] containing frame f.
Run shot_of(std::span<const int> cuts, size_t n, size_t f) {
  Run r{0, n - 1};
  for (int c : cuts) {
    if (c <= 0 || static_cast<size_t>(c) >= n) continue;
    if (static_cast<size_t>(c) <= f) r.first = std::max(r.first, static_cast<size_t>(c));
    else r.last = std::min(r.last, static_cast<size_t>(c) - 1);
  }
  return r;
}

// Planted runs; a run never continues across a cut.
std::vector<Run> runs(const Contacts& c, int bit, std::span<const int> cuts) {
  std::vector<Run> out;
  for (size_t f = 0; f < c.size(); ++f)
    if (planted(c, f, bit) && (f == 0 || !planted(c, f - 1, bit) || is_cut(cuts, f))) {
      size_t e = f;
      while (planted(c, e + 1, bit) && !is_cut(cuts, e + 1)) ++e;
      out.push_back({f, e});
    }
  return out;
}

using Joints = std::array<Vec3, kBoneCount>;

std::vector<Joints> fk_all(const BodyAnim& a) {
  std::vector<Joints> out;
  out.reserve(a.local.size());
  for (size_t f = 0; f < a.local.size(); ++f) out.push_back(forward_kinematics(a.skel, a.root[f], a.local[f]));
  return out;
}

float median(std::vector<float> v) {
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  return v[mid];
}

}  // namespace

BodyAnim lock_feet(const BodyAnim& anim, const Contacts& contacts, float height_m) {
  BodyAnim out = anim;
  const size_t n = anim.local.size();
  if (n == 0 || contacts.size() != n) return out;
  const float ankle_lift = kAnkleHeightFraction * height_m;

  // 1. Floor, per shot (each shot has its own camera and floor estimate).
  auto joints = fk_all(out);
  for (size_t a = 0; a < n;) {
    const Run shot = shot_of(anim.cuts, n, a);
    std::vector<float> soles;
    for (size_t f = shot.first; f <= shot.last; ++f)
      for (const Leg& l : kLegs)
        if (planted(contacts, f, l.bit)) soles.push_back(std::min(joints[f][l.foot].y - ankle_lift, joints[f][l.toe].y));
    if (!soles.empty()) {
      const float floor = median(soles);
      for (size_t f = shot.first; f <= shot.last; ++f) out.root[f].y -= floor;
    }
    a = shot.last + 1;
  }

  // 2. Root pinning: integrate the negative planted-ankle step.
  joints = fk_all(out);
  Vec3 offset{};
  for (size_t f = 1; f < n; ++f) {
    if (is_cut(anim.cuts, f)) offset = {};  // each shot keeps its own placement
    Vec3 step{};
    int count = 0;
    for (const Leg& l : kLegs)
      if (planted(contacts, f, l.bit) && planted(contacts, f - 1, l.bit) && !is_cut(anim.cuts, f)) {
        step = step + (joints[f][l.foot] - joints[f - 1][l.foot]);
        ++count;
      }
    if (count) offset = offset - step * (1.0f / count);
    out.root[f].x += offset.x;
    out.root[f].z += offset.z;
  }

  // 3. Foot lock.
  joints = fk_all(out);
  for (const Leg& l : kLegs) {
    std::vector<float> weight(n, 0);
    std::vector<Vec3> target(n);
    for (const Run& r : runs(contacts, l.bit, anim.cuts)) {
      std::vector<float> heights;
      for (size_t f = r.first; f <= r.last; ++f) heights.push_back(joints[f][l.foot].y);
      const Vec3 t{joints[r.first][l.foot].x, *std::min_element(heights.begin(), heights.end()), joints[r.first][l.foot].z};
      const Run shot = shot_of(anim.cuts, n, r.first);
      const size_t lo = std::max(shot.first, r.first >= kLockBlendFrames ? r.first - kLockBlendFrames : 0);
      const size_t hi = std::min(shot.last, r.last + kLockBlendFrames);
      for (size_t f = lo; f <= hi; ++f) {
        const size_t d = f < r.first ? r.first - f : f > r.last ? f - r.last : 0;
        const float w = 1.0f - static_cast<float>(d) / (kLockBlendFrames + 1);
        if (w > weight[f]) {
          weight[f] = w;
          target[f] = t;
        }
      }
    }
    for (size_t f = 0; f < n; ++f) {
      if (weight[f] <= 0) continue;
      const Joints& j = joints[f];
      const auto world = world_rotations(out.local[f]);
      // Pin x/z and stop sinking below the run's floor; rising (heel-off, lift-off) follows the track.
      const Vec3 pin{target[f].x, std::max(target[f].y, j[l.foot].y), target[f].z};
      const Vec3 goal = j[l.foot] + (pin - j[l.foot]) * weight[f];
      const Vec3 pole = j[l.lower] + rotate(world[Hips], {0, 0, 0.1f * height_m});
      const auto ik = two_bone_ik(j[l.upper], j[l.lower], j[l.foot], world[l.upper], world[l.lower], goal, pole);
      out.local[f][l.upper] = normalize(conjugate(world[kBoneParents[l.upper]]) * ik.a_world);
      out.local[f][l.lower] = normalize(conjugate(ik.a_world) * ik.b_world);
      out.local[f][l.foot] = normalize(conjugate(ik.b_world) * world[l.foot]);
    }
  }
  return out;
}

float foot_skate_m(const BodyAnim& anim, const Contacts& contacts) {
  if (contacts.size() != anim.local.size()) return 0;
  const auto joints = fk_all(anim);
  float worst = 0;
  for (const Leg& l : kLegs)
    for (const Run& r : runs(contacts, l.bit, anim.cuts))
      for (size_t f = r.first; f <= r.last; ++f) {
        const Vec3 d = joints[f][l.foot] - joints[r.first][l.foot];
        worst = std::max(worst, std::hypot(d.x, d.z));
      }
  return worst;
}

}  // namespace chaos
