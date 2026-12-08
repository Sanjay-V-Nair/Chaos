#pragma once

#include "app/ui/app_model.h"
#include "pose2d/pose_estimator.h"
#include "pose2d/subject_track.h"

#include <cstddef>
#include <filesystem>
#include <mutex>
#include <optional>
#include <span>
#include <string_view>
#include <thread>

namespace chaos {

// The only writer of AppModel. Every failure becomes model.status text; nothing throws.
class AppController {
 public:
  AppController(AppModel& model, PoseModelPaths models);
  ~AppController();  // sets cancel and joins the worker
  AppController(const AppController&) = delete;
  AppController& operator=(const AppController&) = delete;

  void new_project(const std::filesystem::path& dir, const std::filesystem::path& video);
  void open_project(const std::filesystem::path& dir);
  void start_analysis();  // worker thread; tick() stores the cache, then bakes
  void cancel_analysis();
  void select_subject(SubjectChoice c);  // command, then re-bake
  void set_subject_height(float metres);  // command, then re-bake
  void undo();
  void redo();
  void export_clip(std::string_view name);  // write_file_atomic to the project's export_path
  void open_chaos(const std::filesystem::path& file);  // decode_clip_v0 into model.clip
  void set_playback(const Playback& pb) { model_.playback = pb; }  // play/pause, scrub, speed
  void tick(double dt_s);  // advances playback, joins a finished worker, applies its result

 private:
  bool refuse_if_busy();
  void report(const Error& e);
  void after_command(const Result<void>& r);
  void rebake();
  void apply_analysis(Result<DetectionCache> result);
  void advance_playback(double dt_s);

  AppModel& model_;
  PoseModelPaths models_;
  std::thread worker_;
  std::mutex slot_mutex_;
  std::optional<Result<DetectionCache>> slot_;  // worker → main thread, guarded by slot_mutex_
};

// Frame index for time t: last frame with time ≤ t (no interpolation in phase 1). 0 for empty times.
std::size_t frame_at(std::span<const double> times, double t);

}  // namespace chaos
