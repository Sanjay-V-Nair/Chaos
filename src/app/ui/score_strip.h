#pragma once

// A per-frame score timeline: one coloured cell per frame, bad to good.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

namespace chaos {

// IM_COL32: red at 0, yellow at 50, green at 100.
std::uint32_t score_color(float match);

// Draws a strip as wide as the next item, with `current` marked and the number on hover. Where several frames share a
// pixel the worst one shows. Returns the frame the user clicked or dragged to. match: nullopt = no score, drawn grey.
std::optional<std::size_t> score_strip(const char* label, std::size_t frames, std::size_t current,
                                       const std::function<std::optional<float>(std::size_t)>& match);

}  // namespace chaos
