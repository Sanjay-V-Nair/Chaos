#pragma once

// Test helper: writes RGBA8 pixels as a PNG with ImageIO.

#include <ApplicationServices/ApplicationServices.h>
#include <ImageIO/ImageIO.h>

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace chaos::test {

inline bool write_png(const std::filesystem::path& path, int w, int h, const std::vector<std::uint8_t>& rgba) {
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGDataProviderRef data = CGDataProviderCreateWithData(nullptr, rgba.data(), rgba.size(), nullptr);
  CGImageRef img = CGImageCreate(w, h, 8, 32, static_cast<std::size_t>(w) * 4, cs,
                                 kCGImageAlphaLast | kCGBitmapByteOrderDefault, data, nullptr, false, kCGRenderingIntentDefault);
  const std::string s = path.string();
  CFURLRef url = CFURLCreateFromFileSystemRepresentation(nullptr, reinterpret_cast<const UInt8*>(s.data()),
                                                         static_cast<CFIndex>(s.size()), false);
  CGImageDestinationRef dst = CGImageDestinationCreateWithURL(url, CFSTR("public.png"), 1, nullptr);
  bool ok = false;
  if (dst) {
    CGImageDestinationAddImage(dst, img, nullptr);
    ok = CGImageDestinationFinalize(dst);
    CFRelease(dst);
  }
  CFRelease(url);
  CGImageRelease(img);
  CGDataProviderRelease(data);
  CGColorSpaceRelease(cs);
  return ok;
}

}  // namespace chaos::test
