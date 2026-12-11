#include "solve/contacts.h"

#include "solve/kinematics.h"

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

// Sets runs of `from` shorter than kMinContactRun to the opposite state. Runs touching either end are kept.
void drop_short_runs(std::vector<bool>& s, bool from) {
  const size_t n = s.size();
  for (size_t i = 0; i < n;) {
    size_t j = i;
    while (j < n && s[j] == s[i]) ++j;
    if (s[i] == from && i > 0 && j < n && j - i < static_cast<size_t>(kMinContactRun))
      for (size_t k = i; k < j; ++k) s[k] = !from;
    i = j;
  }
}

}  // namespace

Contacts detect_contacts(const BodyAnim& anim, float height_m, std::span<const ContactOverride> overrides) {
  const size_t n = anim.local.size();
  Contacts out(n, 0);
  if (n == 0) return out;
  std::vector<std::array<Vec3, kBoneCount>> joints;
  joints.reserve(n);
  for (size_t f = 0; f < n; ++f) joints.push_back(forward_kinematics(anim.skel, anim.root[f], anim.local[f]));

  std::vector<size_t> bounds{0};
  for (int c : anim.cuts)
    if (c > 0 && static_cast<size_t>(c) < n && static_cast<size_t>(c) > bounds.back()) bounds.push_back(c);
  bounds.push_back(n);
  auto foot_h = [&](size_t f, int ankle, int toe) {
    return std::min(joints[f][ankle].y - kAnkleHeightFraction * height_m, joints[f][toe].y);
  };
  for (size_t s = 0; s + 1 < bounds.size(); ++s) {
    const size_t a = bounds[s], b = bounds[s + 1];
    // Upside down (feet above the hips in most frames): no floor to stand on.
    std::vector<float> lift, low;
    for (size_t f = a; f < b; ++f) {
      lift.push_back(joints[f][Hips].y - (joints[f][LeftFoot].y + joints[f][RightFoot].y) / 2);
      low.push_back(std::min(foot_h(f, LeftFoot, LeftToes), foot_h(f, RightFoot, RightToes)));
    }
    std::nth_element(lift.begin(), lift.begin() + lift.size() / 2, lift.end());
    if (lift[lift.size() / 2] < 0) continue;
    // Floor of this shot: 5th percentile of the lower foot's height (each shot has its own camera).
    const size_t k = low.size() / 20;
    std::nth_element(low.begin(), low.begin() + k, low.end());
    const float floor = low[k];
    for (Foot foot : {Foot::left, Foot::right}) {
      const int ankle = foot == Foot::left ? LeftFoot : RightFoot, toe = foot == Foot::left ? LeftToes : RightToes;
      std::vector<bool> planted(b - a, false);
      bool on = false;
      for (size_t f = a; f < b; ++f) {
        const float ankle_h = joints[f][ankle].y - kAnkleHeightFraction * height_m, toe_h = joints[f][toe].y;
        const int lower = ankle_h <= toe_h ? ankle : toe;
        const size_t p = f == a ? a : f - 1, q = f == a ? std::min(a + 1, b - 1) : f;
        const Vec3 d = joints[q][lower] - joints[p][lower];
        const float speed = q > p ? std::hypot(d.x, d.z) * static_cast<float>(anim.rate_hz) : 0.0f;
        const float h = foot_h(f, ankle, toe) - floor;
        on = on ? !(h > kContactExitHeight || speed > kContactExitSpeed)
                : h < kContactEnterHeight && speed < kContactEnterSpeed;
        planted[f - a] = on;
      }
      drop_short_runs(planted, true);
      drop_short_runs(planted, false);
      const auto bit = static_cast<std::uint8_t>(1u << static_cast<int>(foot));
      for (size_t f = a; f < b; ++f)
        if (planted[f - a]) out[f] |= bit;
    }
  }
  for (const auto& o : overrides) {
    const auto bit = static_cast<std::uint8_t>(1u << static_cast<int>(o.foot));
    for (size_t f = o.first; f <= o.last && f < n; ++f) out[f] = o.planted ? (out[f] | bit) : (out[f] & ~bit);
  }
  return out;
}

}  // namespace chaos
