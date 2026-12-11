#pragma once

// Zero-lag low-pass filtering of joint tracks (spec §8.4).

#include <span>
#include <vector>

namespace chaos {

inline constexpr double kBodyCutoffHz = 6.0;
inline constexpr double kEndCutoffHz = 9.0;  // wrists, ankles, toes, heels

// 2nd-order Butterworth low-pass run forward then backward. The design cutoff is cutoff_hz / 0.802 so the
// two-pass response has its -3 dB point at cutoff_hz. Odd reflection pads both ends.
// The design cutoff is clamped to 0.4 × rate. Fewer than 3 samples return the input unchanged.
std::vector<double> butterworth_zero_lag(std::span<const double> x, double rate_hz, double cutoff_hz);

}  // namespace chaos
