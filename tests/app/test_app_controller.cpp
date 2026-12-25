#include "app/ui/app_controller.h"
#include "../project/synthetic_project.h"
#include "codec/clip_codec.h"
#include "codec/error_metric.h"
#include "../media/synth_video.h"
#include "../rig/rig_builders.h"
#include "core/file_io.h"
#include "core/log.h"
#include "image_write.h"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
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
  const auto log_path = open_log_file(dir / "logs");
  REQUIRE(log_path);
  for (int i = 0; i < 5; ++i) c.show_frame(0);  // the Video window asks on every UI frame
  close_log_file();
  std::ifstream log_in(*log_path);
  int shown = 0;
  for (std::string line; std::getline(log_in, line);) shown += line.find("action show_frame") != std::string::npos;
  CHECK(shown == 1);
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

TEST_CASE("controller shows rig materials and assigns a texture") {
  const fs::path dir = fresh_dir("chaos_ctrl_mat");
  const fs::path rig_dir = fresh_dir("chaos_ctrl_mat_rig");
  fs::create_directories(rig_dir / "Textures");
  const fs::path rig = rig_dir / "hero.fbx";
  {
    const std::vector<test::FbxMesh> meshes{{0, "Skin", "C:\\art\\body.png"}, {0, "Cap", "D:/x/cap.png"}};
    const std::string text = test::fbx_text(test::mixamo_fbx_nodes(), 1, 1, meshes);
    REQUIRE(write_file_atomic(rig, std::span(reinterpret_cast<const std::byte*>(text.data()), text.size())).has_value());
  }
  REQUIRE(test::write_png(rig_dir / "Textures" / "body.png", 2, 1, {255, 0, 0, 255, 0, 255, 0, 255}));
  { std::ofstream(rig_dir / "Textures" / "cap.png") << "not an image"; }

  AppModel model;
  AppController c(model, kModels);
  c.new_project(dir, CHAOS_DEMO_IMAGE);
  c.start_analysis();
  tick_until_idle(model, c);
  REQUIRE(model.clip);
  c.load_rig(rig);
  INFO(model.status);
  REQUIRE(model.rig_mesh);
  CHECK(model.rig_mesh->positions.size() == 6);
  REQUIRE(model.materials.size() == 2);
  CHECK(model.materials[0].name == "Skin");
  CHECK(model.materials[0].found);
  CHECK(model.materials[0].readable);
  REQUIRE(model.textures.size() == 2);
  REQUIRE(model.textures[0]);
  CHECK(model.textures[0]->width == 2);
  CHECK(model.materials[1].found);
  CHECK_FALSE(model.materials[1].readable);  // a broken file is shown, the rig still loads
  CHECK_FALSE(model.textures[1]);
  CHECK(model.texture_candidates.size() == 2);

  const auto version = model.mesh_version;
  c.set_material_texture("Skin", "");
  CHECK_FALSE(model.textures[0]);
  CHECK(model.materials[0].overridden);
  CHECK(model.mesh_version > version);
  c.set_material_color("Skin", {0, 0, 1});
  CHECK(model.materials[0].color.z == 1.0f);
  c.undo();
  c.undo();
  REQUIRE(model.textures[0]);
  CHECK_FALSE(model.materials[0].overridden);
  const RgbaImage* decoded = model.textures[0].get();
  c.set_material_color("Cap", {1, 0, 0});
  CHECK(model.textures[0].get() == decoded);  // a command shares the decoded image, never copies it

  c.set_material_texture("Cap", (rig_dir / "Textures" / "body.png").string());
  CHECK(model.materials[1].readable);
  REQUIRE(model.textures[1]);

  // Re-exported over the same path: Load reads the new file.
  {
    const std::vector<test::FbxMesh> meshes{{0, "Jersey", "body.png"}};
    const std::string text = test::fbx_text(test::mixamo_fbx_nodes(), 1, 1, meshes);
    REQUIRE(write_file_atomic(rig, std::span(reinterpret_cast<const std::byte*>(text.data()), text.size())).has_value());
  }
  c.load_rig(rig);
  REQUIRE(model.materials.size() == 1);
  CHECK(model.materials[0].name == "Jersey");
}

TEST_CASE("scores follow the clip") {
  const fs::path dir = fs::temp_directory_path() / "chaos_ctrl_scores", empty = fresh_dir("chaos_ctrl_scores_empty");
  test::make_synthetic_project(dir, CHAOS_DEMO_IMAGE, test::synthetic_cache(1));
  AppModel model;
  AppController c(model, kModels);
  c.open_project(dir);
  REQUIRE(model.clip);
  REQUIRE(model.scores);
  CHECK(model.scores->video.size() == model.clip->frames());
  c.export_clip("a");
  c.open_chaos(model.project->export_path("a"));
  REQUIRE(model.clip);
  CHECK_FALSE(model.scores);  // a loose file has no video behind it
  c.undo();                   // nothing to undo: still that file
  CHECK_FALSE(model.scores);
  c.open_project(dir);
  CHECK(model.scores);
  c.new_project(empty, CHAOS_DEMO_IMAGE);
  CHECK_FALSE(model.scores);
}
