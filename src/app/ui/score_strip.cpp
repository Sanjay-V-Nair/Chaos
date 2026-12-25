#include "app/ui/score_strip.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

constexpr ImU32 kUnscored = IM_COL32(70, 70, 74, 255);
constexpr float kStripHeight = 14;

using Match = std::function<std::optional<float>(std::size_t)>;

// The worst scored frame of [a, b).
std::optional<float> worst(const Match& match, std::size_t a, std::size_t b) {
  std::optional<float> w;
  for (std::size_t f = a; f < b; ++f)
    if (const auto m = match(f); m && (!w || *m < *w)) w = m;
  return w;
}

void draw_cells(ImVec2 at, ImVec2 size, std::size_t frames, const Match& match) {
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const auto columns = std::min(frames, static_cast<std::size_t>(size.x));
  for (std::size_t c = 0; c < columns; ++c) {
    const auto w = worst(match, c * frames / columns, (c + 1) * frames / columns);
    const float x0 = at.x + size.x * static_cast<float>(c) / static_cast<float>(columns);
    const float x1 = at.x + size.x * static_cast<float>(c + 1) / static_cast<float>(columns);
    dl->AddRectFilled({x0, at.y}, {x1, at.y + size.y}, w ? score_color(*w) : kUnscored);
  }
}

}  // namespace

std::uint32_t score_color(float match) {
  const float t = std::clamp(match, 0.0f, 100.0f) / 50;  // 0 red, 1 yellow, 2 green
  const float r = t < 1 ? 215 : 215 - 165 * (t - 1);
  const float g = t < 1 ? 60 + 130 * t : 190 - 15 * (t - 1);
  return IM_COL32(static_cast<int>(r), static_cast<int>(g), 60, 255);
}

std::optional<std::size_t> score_strip(const char* label, std::size_t frames, std::size_t current, const Match& match) {
  const ImVec2 at = ImGui::GetCursorScreenPos();
  const ImVec2 size{std::max(1.0f, ImGui::CalcItemWidth()), kStripHeight};
  ImGui::InvisibleButton(label, size);
  if (frames == 0) return std::nullopt;
  draw_cells(at, size, frames, match);
  const float x = at.x + size.x * (static_cast<float>(current) + 0.5f) / static_cast<float>(frames);
  ImGui::GetWindowDrawList()->AddLine({x, at.y - 1}, {x, at.y + size.y + 1}, IM_COL32_WHITE, 2);
  const float u = std::clamp((ImGui::GetIO().MousePos.x - at.x) / size.x, 0.0f, 1.0f);
  const std::size_t under = std::min(frames - 1, static_cast<std::size_t>(u * static_cast<float>(frames)));
  if (ImGui::IsItemHovered()) {
    if (const auto m = match(under)) ImGui::SetTooltip("Frame %zu: %.0f", under + 1, *m);
    else ImGui::SetTooltip("Frame %zu: not seen", under + 1);
  }
  return ImGui::IsItemActive() ? std::optional(under) : std::nullopt;
}

}  // namespace chaos
