#pragma once

// Camera cut detection from per-frame luma histograms (spec §8.2). Deterministic.

#include "core/image.h"

#include <array>
#include <span>
#include <vector>

namespace chaos {

inline constexpr int kLumaBins = 64;

// Normalised (sums to 1) histogram of Rec.601 luma, 64 bins.
std::array<float, kLumaBins> luma_histogram(ImageView img);

// Frame i (> 0) starts a new shot when d(i-1, i) > max(6 × median d, 0.25), where d is half the L1 distance
// between histograms, and both d(i-1, i+1) and d(i-2, i) (where those frames exist) are above the same
// threshold, so neither edge of a one-frame flash is a cut. Returns ascending frame indices.
std::vector<int> detect_cuts(std::span<const std::array<float, kLumaBins>> hist);

}  // namespace chaos
