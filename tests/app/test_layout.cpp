#include "app/ui/layout.h"

#include <catch2/catch_test_macros.hpp>
#include <imgui.h>
#include <imgui_internal.h>

#include <string>

using namespace chaos;

TEST_CASE("default layout docks every window into its Unreal-style area and keeps the centre free", "[layout]") {
  ImGuiContext* ctx = ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
  io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;  // headless: the font atlas is never uploaded
  io.DisplaySize = {1600, 900};
  io.DeltaTime = 1.0f / 60;
  io.IniFilename = nullptr;
  ImGui::NewFrame();
  const ImGuiID dockspace = ImHashStr("test_dockspace");
  const LayoutNodes nodes = build_default_layout(dockspace, {1600, 900});

  for (const auto& [name, area] : kLayout) {
    INFO(name);
    const ImGuiWindowSettings* s = ImGui::FindWindowSettingsByID(ImHashStr(name));
    REQUIRE(s != nullptr);
    CHECK(s->DockId == nodes.area[static_cast<std::size_t>(area)]);
  }
  const ImGuiDockNode* centre = ImGui::DockBuilderGetCentralNode(dockspace);
  REQUIRE(centre != nullptr);
  for (const ImGuiID id : nodes.area) CHECK(id != centre->ID);
  const ImGuiDockNode* left = ImGui::DockBuilderGetNode(nodes.area[static_cast<std::size_t>(LayoutArea::left)]);
  REQUIRE(left != nullptr);
  CHECK(left->Size.x < 1600 * 0.25f);
  CHECK(std::string(kLayout.front().first) == "Project");
  ImGui::EndFrame();
  ImGui::DestroyContext(ctx);
}
