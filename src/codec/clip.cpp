#include "codec/clip.h"

#include <cmath>

namespace chaos {
namespace {

std::unexpected<Error> invalid(std::string message) {
  return std::unexpected(make_error(Errc::invalid_argument, "clip: " + std::move(message)));
}

bool finite(Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

bool unit(Quat q) {
  return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::fabs(1 - std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z)) <= kUnitTolerance;
}

}  // namespace

Result<void> validate_clip(const Clip& c) {
  const size_t bones = c.bone_names.size(), frames = c.frames();
  if (bones == 0 || c.parents.size() != bones || c.offsets.size() != bones)
    return invalid("bone names, parents and offsets must match, at least one bone");
  if (c.rotations.size() != frames * bones || c.confidence.size() != frames * bones || c.contacts.size() != frames)
    return invalid("rotations/confidence/contacts do not match frames × bones");
  for (size_t b = 0; b < bones; ++b)  // every parent is -1 or an earlier bone: a forest, parents first
    if (c.parents[b] < -1 || c.parents[b] >= static_cast<std::int64_t>(b)) return invalid("parents do not form a tree");
  if (!(c.rate_hz > 0) || !std::isfinite(c.rate_hz) || !std::isfinite(c.start_s))
    return invalid("rate must be positive and start finite");
  for (Vec3 v : c.offsets)
    if (!finite(v)) return invalid("non-finite bone offset");
  for (Vec3 v : c.root)
    if (!finite(v)) return invalid("non-finite root position");
  for (Quat q : c.rotations)
    if (!unit(q)) return invalid("rotation is not a unit quaternion");
  for (float v : c.confidence)
    if (!std::isfinite(v)) return invalid("non-finite confidence");
  return {};
}

}  // namespace chaos
