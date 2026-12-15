#pragma once

// The default window arrangement, after Unreal Engine's editor: setup on the left, the outliner (Rig) top right,
// details (Materials, Contacts) bottom right, video and playback along the bottom, the viewport free in the centre.

#include <imgui.h>

#include <array>
#include <utility>

namespace chaos {

enum class LayoutArea { left, right_top, right_bottom, bottom };

inline constexpr std::array<std::pair<const char*, LayoutArea>, 8> kLayout{{
    {"Project", LayoutArea::left},
    {"Subject", LayoutArea::left},
    {"Export", LayoutArea::left},
    {"Rig", LayoutArea::right_top},
    {"Materials", LayoutArea::right_bottom},
    {"Contacts", LayoutArea::right_bottom},
    {"Video", LayoutArea::bottom},
    {"Playback", LayoutArea::bottom},
}};

struct LayoutNodes {
  std::array<ImGuiID, 4> area{};  // by LayoutArea
};

// Rebuilds the dockspace's split tree and docks every window in kLayout. Needs an ImGui context.
LayoutNodes build_default_layout(ImGuiID dockspace, ImVec2 size);

}  // namespace chaos
