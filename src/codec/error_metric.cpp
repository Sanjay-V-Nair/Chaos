#include "codec/error_metric.h"

#include <algorithm>
#include <array>

namespace chaos {

std::vector<Xform> object_space(std::span<const std::int16_t> parents, std::span<const Vec3> offsets, Vec3 root,
                                std::span<const Quat> local) {
  std::vector<Xform> x(parents.size());
  for (size_t b = 0; b < parents.size(); ++b) {
    if (parents[b] < 0) {
      x[b] = {local[b], b == 0 ? root : offsets[b]};
    } else {
      const Xform& p = x[static_cast<size_t>(parents[b])];
      x[b] = {p.r * local[b], rotate(p.r, offsets[b]) + p.t};
    }
  }
  return x;
}

void bone_errors(const Clip& raw, std::span<const Vec3> root_lossy, std::span<const Quat> rot_lossy, std::size_t first,
                 std::size_t count, float shell_m, std::span<float> out) {
  const size_t bones = raw.parents.size();
  std::fill(out.begin(), out.end(), 0.0f);
  const std::array<Vec3, 3> shell{Vec3{shell_m, 0, 0}, Vec3{0, shell_m, 0}, Vec3{0, 0, shell_m}};
  for (size_t f = first; f < first + count; ++f) {
    const auto a = object_space(raw.parents, raw.offsets, raw.root[f], std::span(raw.rotations).subspan(f * bones, bones));
    const auto b = object_space(raw.parents, raw.offsets, root_lossy[f], rot_lossy.subspan(f * bones, bones));
    for (size_t k = 0; k < bones; ++k)
      for (Vec3 v : shell)
        out[k] = std::max(out[k], length((rotate(a[k].r, v) + a[k].t) - (rotate(b[k].r, v) + b[k].t)));
  }
}

std::vector<float> bone_reach(std::span<const std::int16_t> parents, std::span<const Vec3> offsets, float shell_m) {
  std::vector<float> down(parents.size(), 0.0f);
  for (size_t b = parents.size(); b-- > 0;)  // children come after parents
    if (parents[b] >= 0) {
      float& p = down[static_cast<size_t>(parents[b])];
      p = std::max(p, length(offsets[b]) + down[b]);
    }
  for (float& d : down) d += shell_m;
  return down;
}

}  // namespace chaos
