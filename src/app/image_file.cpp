#include "app/image_file.h"

#include <ApplicationServices/ApplicationServices.h>
#include <ImageIO/ImageIO.h>

#include <memory>
#include <string>
#include <system_error>
#include <type_traits>

namespace chaos {
namespace {

// Releases a CoreFoundation object when it goes out of scope.
template <class T>
using CfRef = std::unique_ptr<std::remove_pointer_t<T>, decltype(&CFRelease)>;
template <class T>
CfRef<T> cf(T ref) {
  return CfRef<T>(ref, &CFRelease);
}

std::unexpected<Error> fail(Errc code, const std::filesystem::path& path, std::string_view why) {
  return std::unexpected(make_error(code, "image " + path.string() + ": " + std::string(why)));
}

}  // namespace

Result<RgbaImage> load_image(const std::filesystem::path& path) {
  std::error_code ec;
  if (!std::filesystem::is_regular_file(path, ec)) return fail(Errc::io, path, "no such file");
  const std::string s = path.string();
  auto url = cf(CFURLCreateFromFileSystemRepresentation(nullptr, reinterpret_cast<const UInt8*>(s.data()),
                                                        static_cast<CFIndex>(s.size()), false));
  if (!url) return fail(Errc::io, path, "bad path");
  auto source = cf(CGImageSourceCreateWithURL(url.get(), nullptr));
  if (!source || CGImageSourceGetCount(source.get()) < 1) return fail(Errc::invalid_argument, path, "not an image");
  CGImageRef raw = CGImageSourceCreateImageAtIndex(source.get(), 0, nullptr);
  if (!raw) return fail(Errc::invalid_argument, path, "not an image");
  const std::unique_ptr<CGImage, decltype(&CGImageRelease)> image(raw, &CGImageRelease);

  RgbaImage out;
  out.width = static_cast<int>(CGImageGetWidth(raw));
  out.height = static_cast<int>(CGImageGetHeight(raw));
  if (out.width < 1 || out.height < 1 || out.width > kMaxImageSide || out.height > kMaxImageSide)
    return fail(Errc::invalid_argument, path, "size out of range");
  out.rgba.assign(static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height) * 4, 0);

  // CoreGraphics draws only into premultiplied RGBA; undo the premultiply afterwards.
  auto space = cf(CGColorSpaceCreateWithName(kCGColorSpaceSRGB));
  auto ctx = cf(CGBitmapContextCreate(out.rgba.data(), static_cast<std::size_t>(out.width), static_cast<std::size_t>(out.height), 8,
                                      static_cast<std::size_t>(out.width) * 4, space.get(),
                                      kCGImageAlphaPremultipliedLast | kCGBitmapByteOrderDefault));
  if (!ctx) return fail(Errc::invalid_argument, path, "cannot convert to RGBA");
  CGContextSetBlendMode(ctx.get(), kCGBlendModeCopy);
  CGContextDrawImage(ctx.get(), CGRectMake(0, 0, out.width, out.height), raw);
  for (std::size_t i = 0; i < out.rgba.size(); i += 4) {
    const unsigned a = out.rgba[i + 3];
    if (a == 0 || a == 255) continue;
    for (std::size_t c = 0; c < 3; ++c) out.rgba[i + c] = static_cast<std::uint8_t>(std::min(255u, (out.rgba[i + c] * 255u + a / 2) / a));
  }
  return out;
}

}  // namespace chaos
