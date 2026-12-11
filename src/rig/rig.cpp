#include "rig/rig.h"

namespace chaos {

std::vector<Xform> rig_world_bind(const Rig& rig) {
  std::vector<Xform> w(rig.names.size());
  for (std::size_t b = 0; b < w.size(); ++b) {
    if (rig.parents[b] < 0) {
      w[b] = {rig.bind_r[b], rig.bind_t[b]};
      continue;
    }
    const Xform& p = w[static_cast<std::size_t>(rig.parents[b])];
    w[b] = {normalize(p.r * rig.bind_r[b]), p.t + rotate(p.r, rig.bind_t[b])};
  }
  return w;
}

}  // namespace chaos
