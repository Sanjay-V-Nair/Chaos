#include "rig/bone_map.h"

#include "rig/hungarian.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <vector>

namespace chaos {
namespace {

constexpr float kUnmappedCost = 1.5f;
constexpr float kForbidden = 1e6f;
enum class Side { center, left, right };

struct Names {
  std::vector<std::string_view> exact;   // normalized aliases (sided bones: without the side)
  std::vector<std::string_view> tokens;  // a shared token costs half a name mismatch
};

// Per canonical bone. Sided bones combine each base with "left"/"l" as prefix or suffix (Mixamo "LeftArm",
// Biped "L UpperArm", Unreal "upperarm_l", Unity "LeftUpperArm").
const std::array<Names, kBoneCount>& aliases() {
  static const Names shoulder{{"shoulder", "clavicle"}, {"shoulder", "clavicle", "collar"}};
  static const Names upper_arm{{"upperarm", "arm"}, {"arm"}};
  static const Names lower_arm{{"forearm", "lowerarm"}, {"arm", "elbow"}};
  static const Names hand{{"hand"}, {"hand", "wrist"}};
  static const Names upper_leg{{"upleg", "upperleg", "thigh"}, {"leg", "thigh"}};
  static const Names lower_leg{{"leg", "lowerleg", "calf", "shin"}, {"leg", "knee", "calf"}};
  static const Names foot{{"foot"}, {"foot", "ankle"}};
  static const Names toes{{"toebase", "toes", "toe0", "toe", "ball"}, {"toe", "ball"}};
  static const std::array<Names, kBoneCount> table{
      Names{{"hips", "hip", "pelvis"}, {"hip", "pelvis"}},
      Names{{"spine", "spine01"}, {"spine"}},
      Names{{"spine1", "chest", "spine02"}, {"spine", "chest"}},
      Names{{"spine2", "upperchest", "spine03"}, {"spine", "chest"}},
      Names{{"neck", "neck1", "neck01"}, {"neck"}},
      Names{{"head"}, {"head"}},
      shoulder, upper_arm, lower_arm, hand, shoulder, upper_arm, lower_arm, hand,
      upper_leg, lower_leg, foot, toes, upper_leg, lower_leg, foot, toes};
  return table;
}

Side canonical_side(int b) {
  if (b >= LeftShoulder && b <= LeftHand) return Side::left;
  if (b >= RightShoulder && b <= RightHand) return Side::right;
  if (b >= LeftUpperLeg && b <= LeftToes) return Side::left;
  if (b >= RightUpperLeg) return Side::right;
  return Side::center;
}

float name_term(const std::string& name, int b) {
  const Names& n = aliases()[static_cast<std::size_t>(b)];
  const Side side = canonical_side(b);
  for (std::string_view base : n.exact) {
    if (side == Side::center) {
      if (name == base) return 0;
      continue;
    }
    const std::string full = side == Side::left ? "left" : "right", one = side == Side::left ? "l" : "r";
    for (const std::string& s : {full + std::string(base), one + std::string(base), std::string(base) + one, std::string(base) + full})
      if (name == s) return 0;
  }
  for (std::string_view t : n.tokens)
    if (name.find(t) != std::string::npos) return 0.5f;
  return 1;
}

// Direction of each bone: the mean of its children's offsets; leaves take a fallback.
std::vector<Vec3> directions(std::span<const std::int16_t> parents, std::span<const Vec3> world_pos, std::span<const Vec3> leaf) {
  std::vector<Vec3> d(parents.size(), Vec3{});
  for (std::size_t b = 0; b < parents.size(); ++b)
    if (parents[b] >= 0) {
      const Vec3 off = world_pos[b] - world_pos[static_cast<std::size_t>(parents[b])];
      if (length(off) > 1e-6f) d[static_cast<std::size_t>(parents[b])] = d[static_cast<std::size_t>(parents[b])] + normalize(off);
    }
  for (std::size_t b = 0; b < d.size(); ++b) d[b] = length(d[b]) > 1e-6f ? normalize(d[b]) : leaf[b];
  return d;
}

std::vector<int> depths_below(std::span<const std::int16_t> parents, int root) {
  std::vector<int> depth(parents.size(), -1);
  if (root >= 0) depth[static_cast<std::size_t>(root)] = 0;
  for (std::size_t b = 0; b < parents.size(); ++b)
    if (parents[b] >= 0 && depth[static_cast<std::size_t>(parents[b])] >= 0) depth[b] = depth[static_cast<std::size_t>(parents[b])] + 1;
  return depth;
}

// Hips: a bone named like hips, else the first bone with at least three children that have children of their own.
int find_hips(const Rig& rig, std::span<const std::string> names) {
  for (std::size_t b = 0; b < names.size(); ++b)
    if (name_term(names[b], Hips) == 0) return static_cast<int>(b);
  std::vector<int> branches(rig.names.size(), 0);
  std::vector<bool> has_child(rig.names.size(), false);
  for (std::size_t b = 0; b < rig.parents.size(); ++b)
    if (rig.parents[b] >= 0) has_child[static_cast<std::size_t>(rig.parents[b])] = true;
  for (std::size_t b = 0; b < rig.parents.size(); ++b)
    if (rig.parents[b] >= 0 && has_child[b]) ++branches[static_cast<std::size_t>(rig.parents[b])];
  for (std::size_t b = 0; b < branches.size(); ++b)
    if (branches[b] >= 3) return static_cast<int>(b);
  return 0;
}

}  // namespace

std::string normalized_bone_name(std::string_view name) {
  if (const auto cut = name.find_last_of(":|"); cut != std::string_view::npos) name.remove_prefix(cut + 1);
  std::string s;
  for (char ch : name)
    if (ch != '_' && ch != '.' && ch != '-' && ch != ' ') s += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  for (std::string_view prefix : {"bip001", "bip01"})
    if (s.starts_with(prefix)) {
      s.erase(0, prefix.size());
      break;
    }
  return s;
}

BoneMap map_bones(const Rig& rig) {
  const std::size_t n = rig.names.size();
  std::vector<std::string> names;
  for (const auto& s : rig.names) names.push_back(normalized_bone_name(s));
  const auto world = rig_world_bind(rig);
  std::vector<Vec3> pos;
  for (const Xform& x : world) pos.push_back(x.t);

  // Canonical T-pose directions and depths.
  const Skeleton canon = anthropometric_skeleton(1.75f);
  std::array<Vec3, kBoneCount> cpos{};
  for (int b = 0; b < kBoneCount; ++b) {
    const int p = kBoneParents[static_cast<std::size_t>(b)];
    cpos[static_cast<std::size_t>(b)] = (p < 0 ? Vec3{} : cpos[static_cast<std::size_t>(p)]) + canon.offsets[static_cast<std::size_t>(b)];
  }
  std::array<Vec3, kBoneCount> cleaf{};
  cleaf.fill({0, 1, 0});
  cleaf[LeftHand] = {1, 0, 0};
  cleaf[RightHand] = {-1, 0, 0};
  cleaf[LeftToes] = cleaf[RightToes] = {0, 0, 1};
  const auto cdir = directions(kBoneParents, cpos, cleaf);
  const auto cdepth = depths_below(kBoneParents, Hips);

  const int hips = find_hips(rig, names);
  const auto rdepth = depths_below(rig.parents, hips);
  const std::vector<Vec3> no_leaf(n, Vec3{});
  const auto rdir = directions(rig.parents, pos, no_leaf);
  float lo = pos[0].y, hi = pos[0].y;
  for (const Vec3& p : pos) {
    lo = std::min(lo, p.y);
    hi = std::max(hi, p.y);
  }
  const float side_eps = 0.01f * std::max(hi - lo, 1e-3f);

  const std::size_t cols = n + kBoneCount;
  std::vector<float> cost(kBoneCount * cols, kForbidden);
  std::vector<float> name_cost(kBoneCount * n);
  for (int c = 0; c < kBoneCount; ++c) {
    const auto ci = static_cast<std::size_t>(c);
    cost[ci * cols + n + ci] = kUnmappedCost;
    for (std::size_t r = 0; r < n; ++r) {
      const float nt = name_term(names[r], c);
      name_cost[ci * n + r] = nt;
      float chain = rdepth[r] < 0 ? 2.0f : static_cast<float>(std::abs(rdepth[r] - cdepth[ci])) / 4;
      const float dx = pos[r].x - pos[static_cast<std::size_t>(hips)].x;
      const Side rs = dx > side_eps ? Side::left : dx < -side_eps ? Side::right : Side::center;
      if (rs != canonical_side(c)) chain += 1;
      const float dir = length(rdir[r]) > 0 ? 1 - dot(rdir[r], cdir[ci]) : 0.5f;
      cost[ci * cols + r] = nt + chain + dir;
    }
  }
  const auto assigned = hungarian(cost, kBoneCount, cols);

  BoneMap m{};
  for (int c = 0; c < kBoneCount; ++c) {
    const auto ci = static_cast<std::size_t>(c);
    const int col = assigned[ci];
    const bool mapped = col >= 0 && static_cast<std::size_t>(col) < n;
    m.rig_bone[ci] = mapped ? static_cast<std::int16_t>(col) : -1;
    m.cost[ci] = cost[ci * cols + static_cast<std::size_t>(col)];
    if (mapped && name_cost[ci * n + static_cast<std::size_t>(col)] > 0) m.ambiguous = true;
  }
  // Names can invert a parent and child (AdvancedSkeleton's Shoulder is the upper arm); swap such pairs back.
  auto is_ancestor = [&](int a, int b) {
    for (int p = rig.parents[static_cast<std::size_t>(b)]; p >= 0; p = rig.parents[static_cast<std::size_t>(p)])
      if (p == a) return true;
    return false;
  };
  bool swapped = true;
  for (int pass = 0; swapped && pass < kBoneCount; ++pass) {  // a pass per bone bounds any swap chain
    swapped = false;
    for (int c = 1; c < kBoneCount; ++c) {
      auto& child = m.rig_bone[static_cast<std::size_t>(c)];
      auto& parent = m.rig_bone[static_cast<std::size_t>(kBoneParents[static_cast<std::size_t>(c)])];
      if (child < 0 || parent < 0 || !is_ancestor(child, parent)) continue;
      std::swap(child, parent);
      std::swap(m.cost[static_cast<std::size_t>(c)], m.cost[static_cast<std::size_t>(kBoneParents[static_cast<std::size_t>(c)])]);
      m.ambiguous = swapped = true;
    }
  }
  for (const int core : {Hips, Head, LeftUpperArm, LeftLowerArm, RightUpperArm, RightLowerArm, LeftUpperLeg, LeftLowerLeg,
                         LeftFoot, RightUpperLeg, RightLowerLeg, RightFoot})
    if (m.rig_bone[static_cast<std::size_t>(core)] < 0) m.ambiguous = true;
  return m;
}

Result<BoneMap> apply_fixes(BoneMap map, const Rig& rig, std::span<const BoneFix> fixes) {
  for (const BoneFix& fix : fixes) {
    if (fix.bone < 0 || fix.bone >= kBoneCount) return std::unexpected(make_error(Errc::invalid_argument, "bone fix outside the skeleton"));
    std::int16_t r = -1;
    if (!fix.rig_name.empty()) {
      const auto it = std::find(rig.names.begin(), rig.names.end(), fix.rig_name);
      if (it == rig.names.end()) return std::unexpected(make_error(Errc::invalid_argument, "the rig has no bone named '" + fix.rig_name + "'"));
      r = static_cast<std::int16_t>(it - rig.names.begin());
      for (auto& other : map.rig_bone)
        if (other == r) other = -1;
    }
    map.rig_bone[static_cast<std::size_t>(fix.bone)] = r;
  }
  if (!fixes.empty()) map.ambiguous = false;
  return map;
}

}  // namespace chaos
