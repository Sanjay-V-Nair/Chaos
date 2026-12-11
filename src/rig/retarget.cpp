#include "rig/retarget.h"

#include "codec/error_metric.h"

#include <algorithm>

namespace chaos {
namespace {

std::unexpected<Error> bad(std::string m) { return std::unexpected(make_error(Errc::invalid_argument, "retarget: " + std::move(m))); }

// The canonical bone that sets b's direction: its first child, walking first children past unmapped bones.
int aim_child(int b, const BoneMap& map) {
  for (int c = b;;) {
    int next = -1;
    for (int k = 0; k < kBoneCount; ++k)
      if (kBoneParents[static_cast<std::size_t>(k)] == c) {
        next = k;
        break;
      }
    if (next < 0) return -1;
    if (map.rig_bone[static_cast<std::size_t>(next)] >= 0) return next;
    c = next;
  }
}

}  // namespace

Result<Clip> retarget(const Clip& canonical, const Rig& rig, const BoneMap& map) {
  if (canonical.parents.size() != kBoneCount || canonical.bone_names.size() != kBoneCount) return bad("the clip is not on the 22-bone canonical skeleton");
  const int rig_hips = map.rig_bone[Hips];
  if (rig_hips < 0) return bad("Hips is not mapped");
  const std::size_t n = rig.names.size(), frames = canonical.frames();
  const auto bind = rig_world_bind(rig);

  // Canonical T-pose joint positions (bind rotations are identity).
  std::array<Vec3, kBoneCount> cpos{};
  for (int b = 0; b < kBoneCount; ++b) {
    const int p = kBoneParents[static_cast<std::size_t>(b)];
    cpos[static_cast<std::size_t>(b)] = (p < 0 ? Vec3{} : cpos[static_cast<std::size_t>(p)]) + canonical.offsets[static_cast<std::size_t>(b)];
  }

  // Per rig bone: the canonical bone driving it and the fixed correction S · B (rig bind world rotation, turned so the
  // bone's bind direction matches the canonical T-pose direction).
  std::vector<int> driver(n, -1);
  std::vector<Quat> correction(n);
  std::array<Quat, kBoneCount> aim_fix{};  // S per canonical bone; canonical parents come first
  for (int c = 0; c < kBoneCount; ++c) {
    const int r = map.rig_bone[static_cast<std::size_t>(c)];
    if (r < 0) continue;
    const auto ri = static_cast<std::size_t>(r);
    driver[ri] = c;
    // A leaf (Hand, Head, Toes) has nothing to aim at; it turns with its parent so an A-pose wrist does not stay bent.
    const int cp = kBoneParents[static_cast<std::size_t>(c)];
    Quat s = cp >= 0 ? aim_fix[static_cast<std::size_t>(cp)] : Quat{};
    if (const int aim = aim_child(c, map); aim >= 0) {
      const Vec3 dr = bind[static_cast<std::size_t>(map.rig_bone[static_cast<std::size_t>(aim)])].t - bind[ri].t;
      const Vec3 dc = cpos[static_cast<std::size_t>(aim)] - cpos[static_cast<std::size_t>(c)];
      if (length(dr) > 1e-6f && length(dc) > 1e-6f) s = from_to(normalize(dr), normalize(dc));
    }
    aim_fix[static_cast<std::size_t>(c)] = s;
    correction[ri] = normalize(s * bind[ri].r);
  }

  // Only bone 0 carries root motion in a clip.
  int top = rig_hips;
  while (rig.parents[static_cast<std::size_t>(top)] >= 0) top = rig.parents[static_cast<std::size_t>(top)];
  if (top != 0) return bad("Hips is not under the rig's first bone");
  // Hips height above the lowest mapped joint, so rigs with their origin at the pelvis still scale and ground.
  float canon_low = cpos[Hips].y, rig_low = bind[static_cast<std::size_t>(rig_hips)].t.y;
  for (int c = 0; c < kBoneCount; ++c) {
    canon_low = std::min(canon_low, cpos[static_cast<std::size_t>(c)].y);
    if (const int r = map.rig_bone[static_cast<std::size_t>(c)]; r >= 0) rig_low = std::min(rig_low, bind[static_cast<std::size_t>(r)].t.y);
  }
  const float canon_hips_h = cpos[Hips].y - canon_low, rig_hips_h = bind[static_cast<std::size_t>(rig_hips)].t.y - rig_low;
  if (!(canon_hips_h > 1e-4f) || !(rig_hips_h > 1e-4f)) return bad("Hips must sit above the feet in the bind pose");
  const float scale = rig_hips_h / canon_hips_h;

  Clip out;
  out.bone_names = rig.names;
  out.parents = rig.parents;
  out.offsets = rig.bind_t;
  out.rate_hz = canonical.rate_hz;
  out.start_s = canonical.start_s;
  out.contacts = canonical.contacts;
  out.meta = canonical.meta;
  out.rotations.resize(frames * n);
  out.confidence.resize(frames * n, 1.0f);
  out.root.resize(frames);
  std::vector<Quat> world(n);
  for (std::size_t f = 0; f < frames; ++f) {
    const auto cw = object_space(canonical.parents, canonical.offsets, canonical.root[f],
                                 std::span(canonical.rotations).subspan(f * kBoneCount, kBoneCount));
    for (std::size_t b = 0; b < n; ++b) {
      const int p = rig.parents[b];
      const Quat parent = p < 0 ? Quat{} : world[static_cast<std::size_t>(p)];
      world[b] = driver[b] >= 0 ? normalize(cw[static_cast<std::size_t>(driver[b])].r * correction[b]) : normalize(parent * rig.bind_r[b]);
      out.rotations[f * n + b] = normalize(conjugate(parent) * world[b]);
      if (driver[b] >= 0) out.confidence[f * n + b] = canonical.confidence[f * kBoneCount + static_cast<std::size_t>(driver[b])];
    }
    // Bone 0 carries the root motion: place it so the rig's Hips lands on the scaled canonical Hips.
    out.root[f] = rig.bind_t[0];
    const auto rw = object_space(out.parents, out.offsets, out.root[f], std::span(out.rotations).subspan(f * n, n));
    const Vec3 target = canonical.root[f] * scale + Vec3{0, rig_low - canon_low * scale, 0};  // rig feet on the rig's floor
    out.root[f] = out.root[f] + (target - rw[static_cast<std::size_t>(rig_hips)].t);
  }
  return out;
}

}  // namespace chaos
