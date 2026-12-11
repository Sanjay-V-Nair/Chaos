#include "media/shot_cuts.h"

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

float distance(const std::array<float, kLumaBins>& a, const std::array<float, kLumaBins>& b) {
  float d = 0;
  for (int i = 0; i < kLumaBins; ++i) d += std::fabs(a[i] - b[i]);
  return 0.5f * d;
}

}  // namespace

std::array<float, kLumaBins> luma_histogram(ImageView img) {
  std::array<float, kLumaBins> h{};
  const size_t n = static_cast<size_t>(std::max(0, img.width)) * std::max(0, img.height);
  if (!img.rgb || n == 0) return h;
  for (size_t i = 0; i < n; ++i) {
    const std::uint8_t* p = img.rgb + 3 * i;
    const int y = (299 * p[0] + 587 * p[1] + 114 * p[2]) / 1000;  // 0..255
    h[y * kLumaBins / 256] += 1;
  }
  for (float& v : h) v /= static_cast<float>(n);
  return h;
}

std::vector<int> detect_cuts(std::span<const std::array<float, kLumaBins>> hist) {
  std::vector<int> cuts;
  if (hist.size() < 2) return cuts;
  std::vector<float> d(hist.size() - 1);
  for (size_t i = 1; i < hist.size(); ++i) d[i - 1] = distance(hist[i - 1], hist[i]);
  std::vector<float> sorted = d;
  std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
  const float threshold = std::max(6 * sorted[sorted.size() / 2], 0.25f);
  for (size_t i = 1; i < hist.size(); ++i) {
    if (d[i - 1] <= threshold) continue;
    if (i + 1 < hist.size() && distance(hist[i - 1], hist[i + 1]) <= threshold) continue;  // flash starts
    if (i >= 2 && distance(hist[i - 2], hist[i]) <= threshold) continue;                    // flash ends
    cuts.push_back(static_cast<int>(i));
  }
  return cuts;
}

}  // namespace chaos
