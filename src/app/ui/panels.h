#pragma once

#include "app/file_dialog.h"
#include "app/orbit_camera.h"
#include "app/skeleton_renderer.h"
#include "app/ui/app_controller.h"
#include "app/ui/app_model.h"

#include <imgui.h>

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace chaos {

// The view: draws ImGui panels from the model and turns clicks into controller calls.
// Owns only view state (text fields, camera).
class Panels {
 public:
  using PathPicker = std::function<std::optional<std::string>(PathKind, const std::string& start)>;
  // video_tex: a registered ImGui user texture of VideoStill::kMaxSide² RGBA, or nullptr (no video view).
  // pick: the dialog behind the "..." buttons.
  Panels(std::string gpu_label, ImTextureData* video_tex, PathPicker pick = pick_path)
      : gpu_label_(std::move(gpu_label)), video_tex_(video_tex), pick_(std::move(pick)) {}

  void draw(const AppModel& model, AppController& controller);
  const OrbitCamera& camera() const { return camera_; }

 private:
  void project_panel(const AppModel& model, AppController& controller);
  void subject_panel(const AppModel& model, AppController& controller);
  void playback_panel(const AppModel& model, AppController& controller);
  void scores_view(const AppModel& model, Playback& pb);  // the strips and numbers under the time slider
  void export_panel(const AppModel& model, AppController& controller);
  void contacts_panel(const AppModel& model, AppController& controller);
  void video_panel(const AppModel& model, AppController& controller);
  void rig_panel(const AppModel& model, AppController& controller);
  void materials_panel(const AppModel& model, AppController& controller);
  void material_picker(const AppModel& model, AppController& controller, std::size_t m);
  void main_menu();
  void dockspace();
  void status_bar(const AppModel& model);
  void camera_input();

  // A typed path with a "..." button that fills it from the native dialog.
  void path_field(const char* label, std::array<char, 1024>& path, PathKind kind, const char* hint = "");

  std::string gpu_label_;
  ImTextureData* video_tex_ = nullptr;
  PathPicker pick_;
  std::uint64_t uploaded_still_ = 0;  // VideoStill::id now in video_tex_
  std::uint32_t video_frame_ = 0;     // source frame shown in the video view
  bool dragging_ = false;
  std::array<float, 2> drag_from_{};  // source pixels
  OrbitCamera camera_;
  std::array<std::array<int, 2>, 2> contact_range_{};  // per foot: first, last frame (1-based in the UI)
  std::size_t contact_frame_ = static_cast<std::size_t>(-1);  // playhead frame the ranges were reset for
  std::array<char, 1024> project_dir_{};
  std::array<char, 1024> video_path_{};
  std::array<char, 128> export_name_{"take1"};
  std::array<char, 1024> chaos_path_{};
  std::array<char, 1024> rig_path_{};
  float height_m_ = 1.75f;
  float hold_deg_ = kHoldDeg;
  bool reset_layout_ = false;                  // Window → Reset layout was chosen
  std::size_t color_material_ = 0;             // material whose colour is being dragged
  std::array<float, 3> color_edit_{};          // its colour while dragging
  bool color_active_ = false;
  std::array<char, 1024> texture_path_{};      // typed texture path in the material picker
};

// Lines for the current playback frame of model.clip, plus the ground grid.
std::vector<LineVertex> viewport_lines(const AppModel& model);
// The rig mesh skinned to the current playback frame of model.rig_clip; nullopt when the mesh is not shown.
std::optional<SkinnedVertices> viewport_mesh(const AppModel& model);

}  // namespace chaos
