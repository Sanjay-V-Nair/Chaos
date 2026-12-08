#include "app/ui/app_controller.h"
#include "codec/clip_v0.h"
#include "../media/synth_video.h"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <filesystem>
#include <thread>
#include <vector>

using namespace chaos;
namespace fs = std::filesystem;

namespace {

fs::path fresh_dir(const char* name) {
  fs::path d = fs::temp_directory_path() / name;
  fs::remove_all(d);
  return d;
}

const PoseModelPaths kModels{CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX};

void tick_until_idle(AppModel& model, AppController& c) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (model.busy && std::chrono::steady_clock::now() < deadline) {
    c.tick(0.01);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  c.tick(0.0);
}

}  // namespace

TEST_CASE("frame_at picks the last frame at or before t") {
  const std::vector<double> times{0, 0.1, 0.3};
  CHECK(frame_at(times, -1) == 0);
  CHECK(frame_at(times, 0.05) == 0);
  CHECK(frame_at(times, 0.3) == 2);
  CHECK(frame_at(times, 9) == 2);
}

TEST_CASE("controller bakes, exports and re-opens identically") {
  const fs::path dir = fresh_dir("chaos_ctrl_bake");
  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  REQUIRE(model.project);
  c.start_analysis();
  tick_until_idle(model, c);
  INFO(model.status);
  REQUIRE(model.clip);
  const ClipV0 baked = *model.clip;
  c.export_clip("a");
  c.open_chaos(model.project->export_path("a"));
  REQUIRE(model.clip);
  CHECK(*model.clip == baked);
  CHECK(model.status.find("error") == std::string::npos);
}

TEST_CASE("destroying the controller mid-analysis joins cleanly") {
  const fs::path dir = fresh_dir("chaos_ctrl_cancel");
  const fs::path video = fs::temp_directory_path() / "chaos_ctrl_cancel.mp4";
  std::vector<double> times(300);
  for (std::size_t i = 0; i < times.size(); ++i) times[i] = static_cast<double>(i) / 30.0;
  test::write_test_video(video, 64, 64, times);
  {
    AppModel model;
    AppController c(model, kModels);
    c.new_project(dir, video);
    REQUIRE(model.project);
    c.start_analysis();
    CHECK(model.busy);
  }
  CHECK_FALSE(fs::exists(dir / "detections.bin"));
}

TEST_CASE("export rejects names that leave the exports folder") {
  const fs::path dir = fresh_dir("chaos_ctrl_name");
  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  model.clip = ClipV0{};
  c.export_clip("../escape");
  CHECK(model.status.starts_with("error: invalid_argument"));
  CHECK_FALSE(fs::exists(dir / "escape.chaos"));
}

TEST_CASE("re-analysis clears a subject picked on the old detections") {
  const fs::path dir = fresh_dir("chaos_ctrl_reanalyse");
  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  c.start_analysis();
  tick_until_idle(model, c);
  c.select_subject({0, 0});
  REQUIRE(model.project->session().subject);
  c.start_analysis();
  tick_until_idle(model, c);
  CHECK_FALSE(model.project->session().subject);
  CHECK(model.status.find("pick the subject again") != std::string::npos);
  c.undo();  // the clear is an ordinary undoable command
  CHECK(model.project->session().subject);
}
