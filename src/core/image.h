#pragma once

#include <cstdint>

namespace chaos {

// Non-owning view of an RGB24 image, rows tightly packed (stride = width * 3).
struct ImageView {
  const std::uint8_t* rgb;
  int width;
  int height;
};

}  // namespace chaos
