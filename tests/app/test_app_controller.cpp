#include "app/ui/app_controller.h"
#include "codec/clip_codec.h"
#include "codec/error_metric.h"
#include "../media/synth_video.h"
#include "../rig/rig_builders.h"
#include "core/file_io.h"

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

const PoseModelPaths kModels{CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX, CHAOS_SAM3DB_DIR};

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
  Clip clip;
  clip.rate_hz = 10;
  clip.start_s = 0.5;
  clip.root.resize(3);
  CHECK(frame_at(clip, -1) == 0);
  CHECK(frame_at(clip, 0.55) == 0);
  CHECK(frame_at(clip, 0.7) == 2);
  CHECK(frame_at(clip, 9) == 2);
  CHECK(clip_end_s(clip) == 0.7);
}

TEST_CASE("controller bakes, exports and re-opens within 0.01 cm") {
  const fs::path dir = fresh_dir("chaos_ctrl_bake");
  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  REQUIRE(model.project);
  c.start_analysis();
  tick_until_idle(model, c);
  INFO(model.status);
  REQUIRE(model.clip);
  const Clip baked = *model.clip;
  c.export_clip("a");
  c.open_chaos(model.project->export_path("a"));
  REQUIRE(model.clip);
  CHECK(model.clip->bone_names == baked.bone_names);
  REQUIRE(model.clip->frames() == baked.frames());
  std::vector<float> err(baked.parents.size());
  bone_errors(baked, model.clip->root, model.clip->rotations, 0, baked.frames(), 0.03f, err);
  for (float e : err) CHECK(e <= 1e-4f);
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
  model.clip = Clip{};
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

TEST_CASE("controller set_contact re-bakes with the override") {
  const fs::path dir = fresh_dir("chaos_ctrl_contact");
  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  c.start_analysis();
  tick_until_idle(model, c);
  REQUIRE(model.clip);
  c.set_contact({Foot::left, 0, 0, false});
  REQUIRE(model.clip);
  CHECK((model.clip->contacts[0] & 1) == 0);
  c.set_contact({Foot::left, 0, 0, true});
  CHECK((model.clip->contacts[0] & 1) == 1);
  c.undo();
  CHECK((model.clip->contacts[0] & 1) == 0);
}

TEST_CASE("controller shows a video frame and tracks a drawn box into the subject") {
  const fs::path dir = fresh_dir("chaos_ctrl_box");
  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  c.start_analysis();
  tick_until_idle(model, c);
  c.show_frame(0);
  REQUIRE(model.still);
  CHECK(model.still->width > 0);
  CHECK(model.still->rgba.size() == static_cast<size_t>(model.still->width) * model.still->height * 4);
  CHECK(model.still->scale > 0);
  CHECK(std::max(model.still->width, model.still->height) <= VideoStill::kMaxSide);
  const auto box = model.project->detections()->frames[0][0].box;
  c.add_subject_box({0, box});
  c.start_box_tracking();
  tick_until_idle(model, c);
  INFO(model.status);
  REQUIRE(model.project->session().subject);
  CHECK(model.project->session().subject->index == 0);
  CHECK(model.project->detections()->frames[0][0].box_score == kDrawnBoxScore);
  CHECK(model.clip);
}

TEST_CASE("controller loads a rig, maps it and exports RIGS") {
  const fs::path dir = fresh_dir("chaos_ctrl_rig");
  const fs::path rig = fs::temp_directory_path() / "chaos_ctrl_rig.fbx";
  {
    const std::string text = test::fbx_text(test::mixamo_fbx_nodes());
    REQUIRE(write_file_atomic(rig, std::span(reinterpret_cast<const std::byte*>(text.data()), text.size())).has_value());
  }
  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  c.start_analysis();
  tick_until_idle(model, c);
  REQUIRE(model.clip);

  c.load_rig(rig);
  INFO(model.status);
  REQUIRE(model.rig);
  REQUIRE(model.bone_map);
  REQUIRE(model.rig_clip);
  CHECK(model.rig_clip->frames() == model.clip->frames());
  CHECK_FALSE(model.bone_map->ambiguous);

  c.map_bone(LeftToes, "");
  CHECK(model.bone_map->rig_bone[LeftToes] == -1);
  c.export_clip("rigged");
  const auto bytes = read_file(model.project->export_path("rigged"));
  REQUIRE(bytes.has_value());
  const auto back = decode_rig(*bytes);
  REQUIRE(back.has_value());
  REQUIRE(back->has_value());
  CHECK((*back)->map[LeftToes] == -1);
  CHECK((*back)->clip.bone_names[static_cast<std::size_t>((*back)->map[Hips])] == "mixamorig:Hips");

  c.map_bone(Hips, "");  // retarget now fails: the panel must stay so the user can undo it there
  CHECK(model.rig);
  CHECK(model.bone_map);
  CHECK_FALSE(model.rig_clip);
  CHECK_FALSE(model.show_rig);
  c.export_clip("no_rig");  // the session names a rig, so exporting without it would silently drop it
  CHECK_FALSE(fs::exists(model.project->export_path("no_rig")));
  c.undo();

  c.undo();  // the fix
  CHECK(model.rig->names[static_cast<std::size_t>(model.bone_map->rig_bone[LeftToes])] == "mixamorig:LeftToeBase");
  c.undo();  // the rig
  CHECK_FALSE(model.rig);
  CHECK_FALSE(model.rig_clip);
}
