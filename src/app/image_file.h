#pragma once

// Texture images for the rig preview, decoded with macOS ImageIO (PNG, JPEG, TGA, TIFF, PSD, BMP).

#include "core/error.h"

#include <cstdint>
#include <filesystem>
#include <vector>

namespace chaos {

inline constexpr int kMaxImageSide = 8192;

struct RgbaImage {
  int width = 0, height = 0;
  std::vector<std::uint8_t> rgba;  // straight (not premultiplied) alpha, sRGB, rows top to bottom
};

// io: the file is missing or unreadable. invalid_argument: not an image ImageIO decodes, or a side over kMaxImageSide.
Result<RgbaImage> load_image(const std::filesystem::path& path);

}  // namespace chaos
