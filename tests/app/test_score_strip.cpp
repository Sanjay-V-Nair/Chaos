#include "app/ui/score_strip.h"

#include <catch2/catch_test_macros.hpp>
#include <imgui.h>

#include <vector>

using namespace chaos;

namespace {
int red(std::uint32_t c) { return static_cast<int>(c >> IM_COL32_R_SHIFT & 255); }
int green(std::uint32_t c) { return static_cast<int>(c >> IM_COL32_G_SHIFT & 255); }
}  // namespace

TEST_CASE("score_color runs red to green") {
  CHECK(red(score_color(0)) > green(score_color(0)) + 80);
  CHECK(green(score_color(100)) > red(score_color(100)) + 80);
  CHECK(std::abs(red(score_color(50)) - green(score_color(50))) < 60);
  CHECK(score_color(-10) == score_color(0));
  CHECK(score_color(400) == score_color(100));
}

TEST_CASE("score_strip returns the frame clicked") {
  ImGuiContext* ctx = ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
  io.DisplaySize = {400, 300};
  io.DeltaTime = 1.0f / 60;
  io.IniFilename = nullptr;
  std::optional<std::size_t> got;
  ImVec2 at{}, size{};
  std::size_t frames = 40;
  auto frame = [&] {
    ImGui::NewFrame();
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize({300, 200});
    ImGui::Begin("w", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);
    const auto hit = score_strip("s", frames, 3, [](std::size_t f) { return f % 2 ? std::optional(50.0f) : std::nullopt; });
    if (hit) got = hit;
    at = ImGui::GetItemRectMin();
    size = ImGui::GetItemRectSize();
    ImGui::End();
    ImGui::Render();
  };
  frame();
  frame();
  CHECK_FALSE(got);
  io.AddMousePosEvent(at.x + size.x * 0.76f, at.y + size.y / 2);
  frame();
  io.AddMouseButtonEvent(0, true);
  frame();
  REQUIRE(got);
  CHECK(*got == 30);
  io.AddMousePosEvent(at.x + size.x + 500, at.y);  // dragged past the end
  frame();
  CHECK(*got == 39);
  io.AddMouseButtonEvent(0, false);
  frame();
  for (std::size_t n : {std::size_t{0}, std::size_t{1}, std::size_t{100000}}) {  // more frames than pixels, or none
    frames = n;
    frame();
  }
  ImGui::DestroyContext(ctx);
}
