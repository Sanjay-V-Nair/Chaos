#include "app/ui/app_controller.h"

#include "core/file_io.h"
#include "project/session.h"

#include <algorithm>
#include <utility>

namespace chaos {

std::size_t frame_at(std::span<const double> times, double t) {
  const auto it = std::upper_bound(times.begin(), times.end(), t);
  return it == times.begin() ? 0 : static_cast<std::size_t>(it - times.begin() - 1);
}

AppController::AppController(AppModel& model, PoseModelPaths models) : model_(model), models_(std::move(models)) {}

AppController::~AppController() {
  model_.progress.cancel = true;
  if (worker_.joinable()) worker_.join();
}

void AppController::report(const Error& e) {
  model_.status = "error: " + std::string(to_string(e.code)) + ": " + e.message;
}

bool AppController::refuse_if_busy() {
  if (model_.busy) model_.status = "analysis running: cancel it first";
  return model_.busy;
}

void AppController::new_project(const std::filesystem::path& dir, const std::filesystem::path& video) {
  if (refuse_if_busy()) return;
  auto p = Project::create(dir, video);
  if (!p) return report(p.error());
  model_.project = std::move(*p);
  model_.clip.reset();
  model_.playback = {};
  model_.status = "project created: press Analyse";
}

void AppController::open_project(const std::filesystem::path& dir) {
  if (refuse_if_busy()) return;
  auto p = Project::open(dir);
  if (!p) return report(p.error());
  model_.project = std::move(*p);
  model_.clip.reset();
  model_.playback = {};
  if (!model_.project->detections()) {
    model_.status = model_.project->detections_stale() ? "source changed: press Analyse" : "no analysis yet: press Analyse";
    return;
  }
  model_.status = "opened project, cached analysis reused";
  rebake();
}

void AppController::start_analysis() {
  if (refuse_if_busy()) return;
  if (!model_.project) {
    model_.status = "open or create a project first";
    return;
  }
  if (worker_.joinable()) worker_.join();  // a finished run whose result tick() already applied
  model_.progress.fraction = 0;
  model_.progress.cancel = false;
  model_.busy = true;
  model_.status = "analysing...";
  // The worker gets copies: the project may not be touched off the main thread.
  worker_ = std::thread([this, video = model_.project->source(), hash = model_.project->source_hash()] {
    auto run = [&]() -> Result<DetectionCache> {
      auto pose = PoseEstimator::create(models_);
      if (!pose) return std::unexpected(pose.error());
      return analyze_video(video, hash, **pose, model_.progress);
    };
    auto result = guarded(run);
    std::lock_guard lock(slot_mutex_);
    slot_ = std::move(result);
  });
}

void AppController::cancel_analysis() {
  if (model_.busy) model_.progress.cancel = true;
}

void AppController::apply_analysis(Result<DetectionCache> result) {
  model_.busy = false;
  if (!result) return report(result.error());
  if (auto r = model_.project->store_detections(*result); !r) return report(r.error());
  model_.status = "analysis done";
  if (model_.project->session().subject) {
    // The old (frame, index) points into the replaced detections: it may now name someone else.
    after_command(model_.project->commands().execute(make_clear_subject(model_.project->session())));
    if (model_.status == "saved") model_.status = "analysis done: pick the subject again";
    return;
  }
  rebake();
}

void AppController::rebake() {
  if (!model_.project || !model_.project->detections()) return;
  auto clip = guarded([&] { return bake_clip(*model_.project->detections(), model_.project->session()); });
  if (!clip) {
    model_.clip.reset();
    return report(clip.error());
  }
  model_.clip = std::move(*clip);
}

void AppController::after_command(const Result<void>& r) {
  if (!r) return report(r.error());
  if (auto s = model_.project->save(); !s) return report(s.error());
  model_.status = "saved";
  rebake();
}

void AppController::select_subject(SubjectChoice c) {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_select_subject(model_.project->session(), c)));
}

void AppController::set_subject_height(float metres) {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_subject_height(model_.project->session(), metres)));
}

void AppController::undo() {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().undo());
}

void AppController::redo() {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().redo());
}

void AppController::export_clip(std::string_view name) {
  if (!model_.project || !model_.clip) {
    model_.status = "nothing to export";
    return;
  }
  if (name.empty() || name.front() == '.' || name.find_first_of("/\\") != std::string_view::npos)
    return report(make_error(Errc::invalid_argument, "export name must be a plain file name"));
  auto bytes = encode_clip_v0(*model_.clip);
  if (!bytes) return report(bytes.error());
  const auto path = model_.project->export_path(name);
  if (auto r = write_file_atomic(path, *bytes); !r) return report(r.error());
  model_.status = "exported " + path.string();
}

void AppController::open_chaos(const std::filesystem::path& file) {
  auto bytes = read_file(file);
  if (!bytes) return report(bytes.error());
  auto clip = decode_clip_v0(*bytes);
  if (!clip) return report(clip.error());
  model_.clip = std::move(*clip);
  model_.playback = {};
  model_.status = "opened " + file.string();
}

void AppController::advance_playback(double dt_s) {
  Playback& pb = model_.playback;
  if (!pb.playing || !model_.clip || model_.clip->times.empty()) return;
  const double end = model_.clip->times.back();
  pb.time_s += dt_s * pb.speed;
  if (pb.time_s > end) pb.time_s = end > 0 ? 0 : end;  // loop
}

void AppController::tick(double dt_s) {
  advance_playback(dt_s);
  std::optional<Result<DetectionCache>> done;
  {
    std::lock_guard lock(slot_mutex_);
    done.swap(slot_);
  }
  if (!done) return;
  if (worker_.joinable()) worker_.join();
  apply_analysis(std::move(*done));
}

}  // namespace chaos
