#include "pose2d/preprocess.h"

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

// Bilinear sample of channel c at (x, y); `outside` where the sample leaves the image.
float sample(ImageView img, float x, float y, int c, float outside) {
  if (x < -1.0f || y < -1.0f || x > img.width || y > img.height) return outside;
  const int x0 = static_cast<int>(std::floor(x)), y0 = static_cast<int>(std::floor(y));
  const float fx = x - x0, fy = y - y0;
  auto px = [&](int xi, int yi) -> float {
    if (xi < 0 || yi < 0 || xi >= img.width || yi >= img.height) return outside;
    return img.rgb[(static_cast<size_t>(yi) * img.width + xi) * 3 + c];
  };
  return (px(x0, y0) * (1 - fx) + px(x0 + 1, y0) * fx) * (1 - fy) +
         (px(x0, y0 + 1) * (1 - fx) + px(x0 + 1, y0 + 1) * fx) * fy;
}

// Clamped bilinear sample (resize semantics: edges repeat).
float sample_clamped(ImageView img, float x, float y, int c) {
  x = std::clamp(x, 0.0f, static_cast<float>(img.width - 1));
  y = std::clamp(y, 0.0f, static_cast<float>(img.height - 1));
  return sample(img, x, y, c, 0.0f);
}

constexpr std::array<float, 3> kMean{123.675f, 116.28f, 103.53f};
constexpr std::array<float, 3> kStd{58.395f, 57.12f, 57.375f};

}  // namespace

Letterbox letterbox_bgr(ImageView img, int size) {
  const float ratio = std::min(static_cast<float>(size) / img.height, static_cast<float>(size) / img.width);
  const int rw = static_cast<int>(img.width * ratio), rh = static_cast<int>(img.height * ratio);
  const size_t plane = static_cast<size_t>(size) * size;
  Letterbox out{std::vector<float>(3 * plane, 114.0f), ratio};
  for (int y = 0; y < rh; ++y) {
    const float sy = (y + 0.5f) / ratio - 0.5f;  // half-pixel centres, like cv2.resize
    for (int x = 0; x < rw; ++x) {
      const float sx = (x + 0.5f) / ratio - 0.5f;
      const size_t i = static_cast<size_t>(y) * size + x;
      out.chw[i] = sample_clamped(img, sx, sy, 2);              // B
      out.chw[plane + i] = sample_clamped(img, sx, sy, 1);      // G
      out.chw[2 * plane + i] = sample_clamped(img, sx, sy, 0);  // R
    }
  }
  return out;
}

CropBox crop_box(const std::array<float, 4>& b) {
  CropBox box{(b[0] + b[2]) * 0.5f, (b[1] + b[3]) * 0.5f, (b[2] - b[0]) * 1.25f, (b[3] - b[1]) * 1.25f};
  const float aspect = static_cast<float>(kPoseWidth) / kPoseHeight;
  if (box.w > box.h * aspect)
    box.h = box.w / aspect;
  else
    box.w = box.h * aspect;
  return box;
}

std::vector<float> affine_crop_rgb(ImageView img, const CropBox& box) {
  const size_t plane = static_cast<size_t>(kPoseWidth) * kPoseHeight;
  std::vector<float> out(3 * plane);
  const float sx = box.w / kPoseWidth, sy = box.h / kPoseHeight;
  for (int v = 0; v < kPoseHeight; ++v) {
    const float y = (v - kPoseHeight * 0.5f) * sy + box.cy;
    for (int u = 0; u < kPoseWidth; ++u) {
      const float x = (u - kPoseWidth * 0.5f) * sx + box.cx;
      const size_t i = static_cast<size_t>(v) * kPoseWidth + u;
      for (int c = 0; c < 3; ++c) out[c * plane + i] = (sample(img, x, y, c, 0.0f) - kMean[c]) / kStd[c];
    }
  }
  return out;
}

std::array<Keypoint, kHalpeCount> decode_simcc(std::span<const float> simcc_x, std::span<const float> simcc_y,
                                               const CropBox& box) {
  std::array<Keypoint, kHalpeCount> out{};
  for (int j = 0; j < kHalpeCount; ++j) {
    auto xs = simcc_x.subspan(static_cast<size_t>(j) * kSimccX, kSimccX);
    auto ys = simcc_y.subspan(static_cast<size_t>(j) * kSimccY, kSimccY);
    auto mx = std::max_element(xs.begin(), xs.end());
    auto my = std::max_element(ys.begin(), ys.end());
    const float score = (*mx + *my) * 0.5f;
    if (score <= 0.0f) {
      out[j] = {-1.0f, -1.0f, 0.0f};
      continue;
    }
    const float lx = (mx - xs.begin()) / 2.0f, ly = (my - ys.begin()) / 2.0f;
    out[j] = {lx / kPoseWidth * box.w + box.cx - box.w * 0.5f, ly / kPoseHeight * box.h + box.cy - box.h * 0.5f, score};
  }
  return out;
}

}  // namespace chaos
