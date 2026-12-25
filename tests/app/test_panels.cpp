#include "app/ui/app_controller.h"
#include "../project/synthetic_project.h"
#include "app/ui/panels.h"
#include "../rig/fbx_text.h"
#include "../rig/rig_builders.h"
#include "core/file_io.h"
#include "core/log.h"

#include <catch2/catch_test_macros.hpp>
#include <imgui.h>
#include <imgui_internal.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <thread>
#include <filesystem>
#include <fstream>
#include <sstream>

using namespace chaos;
namespace fs = std::filesystem;

namespace {

// Draws the real panels for `frames` frames in a headless ImGui context.
void draw_frames(Panels& panels, const AppModel& model, AppController& c, int frames) {
  for (int i = 0; i < frames; ++i) {
    ImGui::NewFrame();
    panels.draw(model, c);
    ImGui::Render();
    // A NaN item extent aborts the app under UBSan (ImTrunc64) and corrupts the layout without it.
    for (ImGuiWindow* w : ImGui::GetCurrentContext()->Windows) {
      INFO(w->Name);
      CHECK(std::isfinite(w->DC.CursorMaxPos.x + w->DC.CursorMaxPos.y + w->DC.IdealMaxPos.x + w->DC.IdealMaxPos.y));
    }
  }
}

}  // namespace

TEST_CASE("panels draw a loaded rig's windows for several frames", "[panels]") {
  const fs::path dir = fs::temp_directory_path() / "chaos_panels";
  fs::remove_all(dir);
  fs::create_directories(dir);
  const char* sample = std::getenv("CHAOS_PANELS_RIG");  // a real FBX to try by hand
  fs::path rig = sample ? fs::path(sample) : dir / "hero.fbx";
  if (!sample) {
    const std::vector<test::FbxMesh> meshes{{0, "Skin", "body.png"}, {0, "Cap", ""}};
    const std::string text = test::fbx_text(test::mixamo_fbx_nodes(), 1, 1, meshes);
    REQUIRE(write_file_atomic(rig, std::span(reinterpret_cast<const std::byte*>(text.data()), text.size())).has_value());
  }

  const auto log_path = open_log_file(dir / "logs");
  REQUIRE(log_path.has_value());
  ImGuiContext* ctx = ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
  io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
  io.DisplaySize = {1280, 800};
  io.DeltaTime = 1.0f / 60;
  io.IniFilename = nullptr;

  AppModel model;
  AppController c(model, {CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX, CHAOS_SAM3DB_DIR});
  Panels panels("test gpu", nullptr);
  draw_frames(panels, model, c, 3);
  c.new_project(dir / "proj", CHAOS_DEMO_IMAGE);
  draw_frames(panels, model, c, 3);
  c.start_analysis();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (model.busy && std::chrono::steady_clock::now() < deadline) {
    c.tick(0.01);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  c.tick(0);
  REQUIRE(model.clip);
  c.load_rig(rig);
  INFO(model.status);
  REQUIRE(model.rig_mesh);
  draw_frames(panels, model, c, 5);
  CHECK(ImGui::FindWindowByName("Materials") != nullptr);
  ImGui::DestroyContext(ctx);
  close_log_file();

  // The event log tells the story of the load.
  std::stringstream text;
  text << std::ifstream(*log_path).rdbuf();
  for (const char* event : {"action load_rig", "command exec\tset_rig", "rig mesh read in", "status: ", "job finished in"}) {
    INFO(event);
    CHECK(text.str().find(event) != std::string::npos);
  }
}

TEST_CASE("panels draw the score strips", "[panels]") {
  const fs::path dir = fs::temp_directory_path() / "chaos_panels_scores";
  test::make_synthetic_project(dir, CHAOS_DEMO_IMAGE, test::synthetic_cache(1));
  const fs::path rig = fs::temp_directory_path() / "chaos_panels_scores.fbx";
  const std::string text = test::fbx_text(test::mixamo_fbx_nodes());
  REQUIRE(write_file_atomic(rig, std::span(reinterpret_cast<const std::byte*>(text.data()), text.size())).has_value());
  ImGuiContext* ctx = ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
  io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
  io.DisplaySize = {1280, 800};
  io.DeltaTime = 1.0f / 60;
  io.IniFilename = nullptr;
  AppModel model;
  AppController c(model, {CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX, CHAOS_SAM3DB_DIR});
  Panels panels("test gpu", nullptr);
  c.open_project(dir);
  REQUIRE(model.scores);
  draw_frames(panels, model, c, 3);
  c.load_rig(rig);
  REQUIRE(model.scores);
  CHECK(model.scores->rig.size() == model.clip->frames());
  draw_frames(panels, model, c, 3);
  c.set_refine(true);
  REQUIRE(model.busy);
  draw_frames(panels, model, c, 3);  // progress, Cancel, export disabled
  c.cancel_analysis();
  while (model.busy) c.tick(0);
  REQUIRE(model.clip_stale);
  draw_frames(panels, model, c, 3);  // Bake again
  const ImGuiWindow* bar = ImGui::FindWindowByName("##status");
  REQUIRE(bar);
  CHECK(bar->DC.CursorMaxPos.y <= bar->Pos.y + bar->Size.y);  // the text is not cut off
  ImGui::DestroyContext(ctx);
}

TEST_CASE("the ... buttons fill the path fields from the file dialog", "[panels]") {
  const fs::path dir = fs::temp_directory_path() / "chaos_panels_pick";
  test::make_synthetic_project(dir, CHAOS_DEMO_IMAGE, test::synthetic_cache(0.5));
  const fs::path rig = fs::temp_directory_path() / "chaos_panels_pick.fbx";
  const std::string text = test::fbx_text(test::mixamo_fbx_nodes());
  REQUIRE(write_file_atomic(rig, std::span(reinterpret_cast<const std::byte*>(text.data()), text.size())).has_value());
  ImGuiContext* ctx = ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
  io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
  io.DisplaySize = {1280, 800};
  io.DeltaTime = 1.0f / 60;
  io.IniFilename = nullptr;
  AppModel model;
  AppController c(model, {CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX, CHAOS_SAM3DB_DIR});
  std::optional<std::string> answer;
  std::vector<std::pair<PathKind, std::string>> asked;
  Panels panels("test gpu", nullptr, [&](PathKind kind, const std::string& start) {
    asked.emplace_back(kind, start);
    return answer;
  });
  draw_frames(panels, model, c, 3);
  const auto press = [&](const char* window, const char* item) {
    INFO(window << " / " << item);
    ImGuiWindow* w = ImGui::FindWindowByName(window);
    REQUIRE(w);
    ImGui::ActivateItemByID(w->GetID(item));
    draw_frames(panels, model, c, 3);
  };
  answer = dir.string();
  press("Project", "...##Folder");
  answer.reset();
  press("Project", "...##Folder");  // cancelled: the field keeps its path, and the dialog starts there
  REQUIRE(asked.size() == 2);
  CHECK(asked[0] == std::pair{PathKind::folder, std::string()});
  CHECK(asked[1] == std::pair{PathKind::folder, dir.string()});
  press("Project", "Open");
  REQUIRE(model.project);
  REQUIRE(model.clip);
  press("Project", "...##Video");
  CHECK(asked.back().first == PathKind::video);

  c.set_refine(true);
  c.cancel_analysis();
  while (model.busy) c.tick(0);
  REQUIRE(model.clip_stale);  // stops an export, not a rig
  answer = rig.string();
  press("Rig", "...##FBX");
  CHECK(asked.back().first == PathKind::rig);
  press("Rig", "Load rig");
  CHECK(model.rig);
  ImGui::DestroyContext(ctx);
}
