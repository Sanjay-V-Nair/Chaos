#pragma once

// Foot contact data shared by the solver and the session's command log.

#include <cstdint>
#include <vector>

namespace chaos {

enum class Foot : std::uint8_t { left = 0, right = 1 };
using Contacts = std::vector<std::uint8_t>;  // per frame: bit 0 left foot planted, bit 1 right

// Frames first..last inclusive.
struct ContactOverride {
  Foot foot;
  std::uint32_t first, last;
  bool planted;
  bool operator==(const ContactOverride&) const = default;
};

}  // namespace chaos
