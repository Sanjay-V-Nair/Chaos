#pragma once

// A character rig read from FBX: bone tree and local bind transforms, metres, right-handed Y up (spec §7.3, §9.1).

#include "codec/error_metric.h"
#include "core/math.h"

#include <cstdint>
#include <string>
#include <vector>

namespace chaos {

struct Rig {
  std::vector<std::string> names;
  std::vector<std::int16_t> parents;  // −1 = root; parents come first
  std::vector<Vec3> bind_t;           // local bind translation (root: world position)
  std::vector<Quat> bind_r;           // local bind rotation
};

// World bind transform of every bone.
std::vector<Xform> rig_world_bind(const Rig& rig);

}  // namespace chaos
