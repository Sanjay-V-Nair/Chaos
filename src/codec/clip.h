#pragma once

// The in-memory animation clip that .chaos files encode: skeleton, per-frame root translation, local bone
// rotations, confidence and foot contacts.

#include "core/error.h"
#include "core/math.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace chaos {

struct Clip {
  std::vector<std::string> bone_names;
  std::vector<std::int16_t> parents;  // -1 = root, else an earlier bone (parents before children)
  std::vector<Vec3> offsets;          // bind offset from parent, metres
  double rate_hz = 30;
  double start_s = 0;
  std::vector<Vec3> root;             // per frame: first root bone's world translation
  std::vector<Quat> rotations;        // [frame][bone], local, unit
  std::vector<float> confidence;      // [frame][bone]
  std::vector<std::uint8_t> contacts; // per frame: bit 0 left foot planted, bit 1 right
  std::string meta;                   // "key=value\n" lines

  std::size_t frames() const { return root.size(); }
  bool operator==(const Clip&) const = default;
};

inline constexpr float kUnitTolerance = 1e-3f;  // |1 − ‖q‖| allowed for a rotation

// Sizes (names = parents = offsets = B ≥ 1; rotations = confidence = F·B; contacts = F), a parent-first forest,
// positive finite rate, finite start, finite values and unit rotations; else invalid_argument.
Result<void> validate_clip(const Clip& c);

}  // namespace chaos
