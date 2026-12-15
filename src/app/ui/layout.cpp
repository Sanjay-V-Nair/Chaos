#include "app/ui/layout.h"

#include <imgui_internal.h>

namespace chaos {

LayoutNodes build_default_layout(ImGuiID dockspace, ImVec2 size) {
  ImGui::DockBuilderRemoveNode(dockspace);
  ImGui::DockBuilderAddNode(dockspace, ImGuiDockNodeFlags_DockSpace | ImGuiDockNodeFlags_PassthruCentralNode);
  ImGui::DockBuilderSetNodeSize(dockspace, size);
  LayoutNodes n;
  ImGuiID centre = dockspace;
  auto& a = n.area;
  a[static_cast<std::size_t>(LayoutArea::left)] = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Left, 0.18f, nullptr, &centre);
  // Fractions apply to what is left: 25 % of the full width once the left 18 % is gone.
  const ImGuiID right = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Right, 0.25f / 0.82f, nullptr, &centre);
  a[static_cast<std::size_t>(LayoutArea::right_top)] =
      ImGui::DockBuilderSplitNode(right, ImGuiDir_Up, 0.45f, nullptr, &a[static_cast<std::size_t>(LayoutArea::right_bottom)]);
  a[static_cast<std::size_t>(LayoutArea::bottom)] = ImGui::DockBuilderSplitNode(centre, ImGuiDir_Down, 0.28f, nullptr, &centre);
  for (const auto& [name, area] : kLayout) ImGui::DockBuilderDockWindow(name, a[static_cast<std::size_t>(area)]);
  ImGui::DockBuilderFinish(dockspace);
  return n;
}

}  // namespace chaos
