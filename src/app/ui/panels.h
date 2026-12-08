#pragma once

#include "app/orbit_camera.h"
#include "app/skeleton_renderer.h"
#include "app/ui/app_controller.h"
#include "app/ui/app_model.h"

#include <array>
#include <string>
#include <vector>

namespace chaos {

// The view: draws ImGui panels from the model and turns clicks into controller calls.
// Owns only view state (text fields, camera).
class Panels {
 public:
  explicit Panels(std::string gpu_label) : gpu_label_(std::move(gpu_label)) {}

  void draw(const AppModel& model, AppController& controller);
  const OrbitCamera& camera() const { return camera_; }

 private:
  void project_panel(const AppModel& model, AppController& controller);
  void subject_panel(const AppModel& model, AppController& controller);
  void playback_panel(const AppModel& model, AppController& controller);
  void export_panel(const AppModel& model, AppController& controller);
  void status_bar(const AppModel& model);
  void camera_input();

  std::string gpu_label_;
  OrbitCamera camera_;
  std::array<char, 1024> project_dir_{};
  std::array<char, 1024> video_path_{};
  std::array<char, 128> export_name_{"take1"};
  std::array<char, 1024> chaos_path_{};
  float height_m_ = 1.75f;
};

// Lines for the current playback frame of model.clip, plus the ground grid.
std::vector<LineVertex> viewport_lines(const AppModel& model);

}  // namespace chaos
