#pragma once

#include "app/ui/app_model.h"
#include "media/video_decoder.h"
#include "pose2d/pose_estimator.h"
#include "pose2d/subject_track.h"
#include "project/analyze.h"
#include "solve/contact_types.h"

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <memory>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <string>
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
  void start_analysis(bool deep = false);  // worker thread; tick() stores the cache, then bakes. deep: see analyze_video
  void add_subject_box(SubjectBox b);   // command; takes effect on start_box_tracking
  void clear_subject_boxes();           // command
  void start_box_tracking();  // worker: 2D + 3D on the drawn boxes, then selects them as the subject and bakes
  void show_frame(std::uint32_t frame);  // decodes into model.still (main thread)
  void cancel_analysis();
  void select_subject(SubjectChoice c);  // command, then re-bake
  void set_subject_height(float metres);  // command, then re-bake
  void set_hold_deg(float deg);           // command, then re-bake
  void set_contact(ContactOverride o);    // command, then re-bake
  void set_refine(bool on);               // command, then re-bake
  void auto_tune();                       // worker: tries Hold still values; a better one becomes one command
  void bake_again();                      // the bake the session needs, after a cancelled one
  void load_rig(const std::filesystem::path& fbx);  // set_rig command, then re-bake; shows the rig
  void map_bone(int canonical, std::string rig_name);  // map_bone command ("" = unmapped), then re-bake
  void set_show_rig(bool on) {
    action(std::string("set_show_rig ") + (on ? "1" : "0"));
    model_.show_rig = on && model_.rig_clip;
    show_rig_after_bake_ = on && model_.busy;
  }
  void set_show_mesh(bool on) {
    action(std::string("set_show_mesh ") + (on ? "1" : "0"));
    model_.show_mesh = on;
  }
  void set_material_texture(std::string material, std::string path);  // command ("" = no texture), then materials refresh
  void set_material_color(std::string material, Vec3 rgb);            // command, then materials refresh
  void undo();
  void redo();
  void export_clip(std::string_view name);  // write_file_atomic to the project's export_path
  void open_chaos(const std::filesystem::path& file);  // decode_clip (codec v1) into model.clip
  void set_playback(const Playback& pb) {  // play/pause, scrub, speed; called every frame, logged on change
    const Playback& was = model_.playback;
    if (pb.playing != was.playing || pb.speed != was.speed || (!pb.playing && pb.time_s != was.time_s))
      action("playback playing=" + std::to_string(pb.playing) + " time=" + std::to_string(pb.time_s) + " speed=" + std::to_string(pb.speed));
    model_.playback = pb;
  }
  void tick(double dt_s);  // advances playback, joins a finished worker, applies its result

 private:
  bool refuse_if_busy();
  void report(const Error& e);  // status line and the error log
  void action(std::string_view what);  // logs one user action
  void after_command(const Result<void>& r);
  void rebake();  // whatever the session needs: the rig only, or a solve (on the worker with Refine on)
  void start_refined_bake();
  void apply_bake(Result<Bake> result, SessionModel solved);  // solved: the inputs it was baked from
  void forget_bake();                     // the baked clip no longer counts as this session's
  void refresh_outputs();                 // rig clip, scores and subject warning for the current clip
  void say_after_bake(std::string text);  // for "saved", before a warning, or once the bake that just started ends
  void rescore();     // clip and rig_clip against the cached video analysis → model.scores
  void drop_clip();   // no clip, no scores, playback at the start
  void rebake_rig();  // session rig → model.rig, bone_map, rig_clip (cleared without a rig)
  void load_rig_mesh();     // model.rig → rig_mesh and texture_candidates, when the rig file changed
  void refresh_materials();  // session overrides + texture search → materials, textures
  void apply_tune(const Result<float>& best_hold);
  void apply_analysis(Result<DetectionCache> result);
  // Runs on the worker; the step it returns runs on the main thread, in tick().
  using Work = std::function<std::function<void()>()>;
  void start_work(std::string status, Work work);
  using Job = std::function<Result<DetectionCache>(PoseEstimator&, BodyEstimator&)>;
  void start_job(std::string status, Job job);  // loads the networks, then runs the job
  void advance_playback(double dt_s);

  AppModel& model_;
  PoseModelPaths models_;
  std::thread worker_;
  std::mutex slot_mutex_;
  std::optional<std::function<void()>> slot_;  // worker → main thread, guarded by slot_mutex_
  std::optional<SessionModel> baked_;      // solve inputs of model.clip, see solve_inputs()
  std::optional<SessionModel> cancelled_;  // solve inputs whose bake the user stopped: not started again by itself
  bool show_rig_after_bake_ = false;       // the rig was asked for while its clip was still baking
  std::string after_bake_;                 // said once the running bake ends
  bool box_job_ = false;                         // the running job tracks drawn boxes
  std::unique_ptr<VideoDecoder> still_decoder_;  // video view; next() yields frame still_next_
  std::uint32_t still_next_ = 0;
  std::uint64_t still_id_ = 0;
  std::chrono::steady_clock::time_point job_started_{};
  std::string logged_status_;  // last status written to the log
  std::string mesh_path_;  // rig file rig_mesh was read from
  std::map<std::string, std::shared_ptr<const RgbaImage>> images_;  // decoded texture files in use, by path; null = unreadable
  std::vector<std::string> found_textures_;  // per rig_mesh material: the file its FBX texture name was found at, or ""
};

// Frame index for time t: last frame with time ≤ t (no interpolation). 0 for an empty clip.
std::size_t frame_at(const Clip& clip, double t);
// Time of the last frame; start_s for an empty clip.
double clip_end_s(const Clip& clip);

}  // namespace chaos
