#include "app/ui/app_controller.h"

#include "project/score_session.h"

#include "core/log.h"

#include "core/file_io.h"
#include "project/session.h"
#include "project/tune.h"
#include "rig/fbx_import.h"
#include "rig/retarget.h"
#include "rig/texture_find.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace chaos {
namespace {
double seconds_since(std::chrono::steady_clock::time_point t) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
}

// The session without what the solve never reads. A new session field counts as read until it is listed here.
SessionModel solve_inputs(SessionModel s) {
  s.subject_boxes.clear();
  s.rig_path.clear();
  s.bone_fixes.clear();
  s.material_overrides.clear();
  return s;
}
}  // namespace

std::size_t frame_at(const Clip& clip, double t) {
  if (clip.frames() == 0) return 0;
  const double f = std::floor((t - clip.start_s) * clip.rate_hz + 1e-6);
  return static_cast<std::size_t>(std::clamp(f, 0.0, static_cast<double>(clip.frames() - 1)));
}

double clip_end_s(const Clip& clip) {
  return clip.frames() == 0 ? clip.start_s : clip.start_s + static_cast<double>(clip.frames() - 1) / clip.rate_hz;
}

AppController::AppController(AppModel& model, PoseModelPaths models) : model_(model), models_(std::move(models)) {}

AppController::~AppController() {
  model_.progress.cancel = true;
  if (worker_.joinable()) worker_.join();
}

void AppController::report(const Error& e) {
  model_.status = "error: " + std::string(to_string(e.code)) + ": " + e.message;
  log(LogLevel::error, model_.status);
}

void AppController::action(std::string_view what) { log(LogLevel::debug, "action " + std::string(what)); }

bool AppController::refuse_if_busy() {
  if (model_.busy) model_.status = "working: cancel it first";
  return model_.busy;
}

void AppController::new_project(const std::filesystem::path& dir, const std::filesystem::path& video) {
  action("new_project dir=" + dir.string() + " video=" + video.string());
  if (refuse_if_busy()) return;
  auto p = Project::create(dir, video);
  if (!p) return report(p.error());
  model_.project = std::move(*p);
  drop_clip();
  model_.still.reset();
  still_decoder_.reset();
  model_.status = "project created: press Analyse";
}

void AppController::open_project(const std::filesystem::path& dir) {
  action("open_project " + dir.string());
  if (refuse_if_busy()) return;
  auto p = Project::open(dir);
  if (!p) return report(p.error());
  model_.project = std::move(*p);
  drop_clip();
  model_.still.reset();
  still_decoder_.reset();
  if (!model_.project->detections()) {
    model_.status = model_.project->detections_stale() ? "source changed: press Analyse" : "no analysis yet: press Analyse";
    return;
  }
  model_.status = "opened project, cached analysis reused";
  rebake();
}

void AppController::start_work(std::string status, Work work) {
  if (refuse_if_busy()) return;
  if (!model_.project) {
    model_.status = "open or create a project first";
    return;
  }
  if (worker_.joinable()) worker_.join();  // a finished run whose result tick() already applied
  model_.progress.fraction = 0;
  model_.progress.cancel = false;
  model_.busy = true;
  model_.status = std::move(status);
  job_started_ = std::chrono::steady_clock::now();
  log(LogLevel::info, "job started: " + model_.status);
  worker_ = std::thread([this, work = std::move(work)] {
    auto step = work();
    std::lock_guard lock(slot_mutex_);
    slot_ = std::move(step);
  });
}

void AppController::start_job(std::string status, Job job) {
  start_work(std::move(status), [this, job = std::move(job)]() -> std::function<void()> {
    auto run = [&]() -> Result<DetectionCache> {
      auto pose = PoseEstimator::create(models_);
      if (!pose) return std::unexpected(pose.error());
      auto body = BodyEstimator::create(models_.body);
      if (!body) return std::unexpected(body.error());
      return job(**pose, **body);
    };
    return [this, result = guarded(run)]() mutable { apply_analysis(std::move(result)); };
  });
}

void AppController::start_analysis(bool deep) {
  action(std::string("start_analysis deep=") + (deep ? "1" : "0"));
  if (!model_.project) return start_job("", {});  // reports "open or create a project first"
  box_job_ = false;
  // The worker gets copies: the project may not be touched off the main thread.
  start_job(deep ? "deep analysis..." : "analysing...", [this, deep, video = model_.project->source(),
                                                         hash = model_.project->source_hash()](PoseEstimator& pose,
                                                                                               BodyEstimator& body) {
    return analyze_video(video, hash, pose, body, model_.progress, deep);
  });
}

void AppController::start_box_tracking() {
  action("start_box_tracking");
  if (!model_.project || !model_.project->detections()) {
    model_.status = "analyse the video first";
    return;
  }
  if (model_.project->session().subject_boxes.empty()) {
    model_.status = "draw a box around the subject first";
    return;
  }
  box_job_ = true;
  start_job("tracking boxes...", [this, video = model_.project->source(), cache = *model_.project->detections(),
                                  keys = model_.project->session().subject_boxes](PoseEstimator& pose, BodyEstimator& body) {
    return track_boxes(video, cache, keys, pose, body, model_.progress);
  });
}

void AppController::add_subject_box(SubjectBox b) {
  action("add_subject_box frame=" + std::to_string(b.frame));
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_add_subject_box(model_.project->session(), b)));
}

void AppController::clear_subject_boxes() {
  action("clear_subject_boxes");
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_clear_subject_boxes(model_.project->session())));
}

void AppController::show_frame(std::uint32_t frame) {
  if (!model_.project || (model_.still && model_.still->frame == frame)) return;  // asked every UI frame
  action("show_frame " + std::to_string(frame));
  // shortcut: decodes forward from the start (or the last shown frame); slow to jump around long clips, add
  // seeking when clips get long.
  if (!still_decoder_ || frame < still_next_) {
    auto dec = VideoDecoder::open(model_.project->source());
    if (!dec) return report(dec.error());
    still_decoder_ = std::move(*dec);
    still_next_ = 0;
  }
  for (;;) {
    auto f = still_decoder_->next();
    if (!f) return report(f.error());
    if (!*f) return;  // past the end
    if (still_next_++ < frame) continue;
    const float scale = std::min({1.0f, static_cast<float>(VideoStill::kMaxSide) / static_cast<float>((*f)->width),
                                  static_cast<float>(VideoStill::kMaxSide) / static_cast<float>((*f)->height)});
    VideoStill st{++still_id_, frame, std::max(1, static_cast<int>((*f)->width * scale)), std::max(1, static_cast<int>((*f)->height * scale)), scale, {}};
    st.rgba.resize(static_cast<size_t>(st.width) * st.height * 4);
    for (int y = 0; y < st.height; ++y)
      for (int x = 0; x < st.width; ++x) {
        const int sx = std::min((*f)->width - 1, static_cast<int>(x / scale));
        const int sy = std::min((*f)->height - 1, static_cast<int>(y / scale));
        const std::uint8_t* src = &(*f)->rgb[(static_cast<size_t>(sy) * (*f)->width + sx) * 3];
        std::uint8_t* dst = &st.rgba[(static_cast<size_t>(y) * st.width + x) * 4];
        dst[0] = src[0], dst[1] = src[1], dst[2] = src[2], dst[3] = 255;
      }
    model_.still = std::move(st);
    return;
  }
}

void AppController::cancel_analysis() {
  action("cancel_analysis");
  if (model_.busy) model_.progress.cancel = true;
}

void AppController::apply_analysis(Result<DetectionCache> result) {
  if (!result) return report(result.error());
  forget_bake();
  if (auto r = model_.project->store_detections(*result); !r) return report(r.error());
  if (box_job_) {
    const SubjectChoice first{model_.project->session().subject_boxes.front().frame, 0};
    after_command(model_.project->commands().execute(make_select_subject(model_.project->session(), first)));
    say_after_bake("boxes tracked");
    return;
  }
  model_.status = "analysis done";
  if (model_.project->session().subject) {
    // The old (frame, index) points into the replaced detections: it may now name someone else.
    after_command(model_.project->commands().execute(make_clear_subject(model_.project->session())));
    say_after_bake("analysis done: pick the subject again");
    return;
  }
  rebake();
}

void AppController::say_after_bake(std::string text) {
  if (model_.busy) after_bake_ = std::move(text);
  else if (model_.status == "saved") model_.status = std::move(text);
  else if (!model_.status.starts_with("error")) model_.status = text + "; " + model_.status;  // a lasting warning, such as the bone mapping
}

void AppController::rebake() {
  if (!model_.project || !model_.project->detections()) return;
  const SessionModel inputs = solve_inputs(model_.project->session());
  if (cancelled_ != inputs) cancelled_.reset();  // asked for something else since: coming back asks for it anew
  const bool current = model_.clip && baked_ == inputs;
  if (current || cancelled_ == inputs) {
    model_.clip_stale = !current;
    refresh_outputs();
    if (!current) say_after_bake("the clip is out of date: press Bake again");
    return;
  }
  if (inputs.refine) return start_refined_bake();
  apply_bake(guarded([&] { return bake_session(*model_.project->detections(), inputs); }), inputs);
}

void AppController::auto_tune() {
  action("auto_tune");
  if (!model_.project || !model_.project->detections()) {
    model_.status = "analyse the video first";
    return;
  }
  start_work("auto-tuning...", [this, cache = *model_.project->detections(),
                                inputs = solve_inputs(model_.project->session())]() -> std::function<void()> {
    auto best = guarded([&] { return tune_hold(cache, inputs, {&model_.progress.cancel, &model_.progress.fraction}); });
    return [this, best = std::move(best)] { apply_tune(best); };
  });
}

void AppController::apply_tune(const Result<float>& best) {
  if (!best && best.error().code == Errc::cancelled) {
    model_.status = "auto-tune cancelled";
    return;
  }
  if (!best) return report(best.error());
  if (*best == model_.project->session().hold_deg) {
    model_.status = "auto-tune: Hold still is already best";
    return;
  }
  char text[64];
  std::snprintf(text, sizeof text, "auto-tune: Hold still set to %g", static_cast<double>(*best));
  after_command(model_.project->commands().execute(make_set_hold_deg(model_.project->session(), *best)));
  say_after_bake(text);
}

void AppController::bake_again() {
  action("bake_again");
  if (!model_.project || refuse_if_busy()) return;
  cancelled_.reset();
  rebake();
}

void AppController::start_refined_bake() {
  // The worker gets copies: the project may not be touched off the main thread.
  start_work("refining...", [this, cache = *model_.project->detections(),
                             inputs = solve_inputs(model_.project->session())]() -> std::function<void()> {
    auto bake = guarded([&] { return bake_session(cache, inputs, {&model_.progress.cancel, &model_.progress.fraction}); });
    return [this, bake = std::move(bake), inputs]() mutable { apply_bake(std::move(bake), std::move(inputs)); };
  });
  model_.clip_stale = true;
  show_rig_after_bake_ = !model_.clip && model_.show_rig;
  if (!model_.clip) rebake_rig();  // nothing to show yet: at least this project's rig, not the last one's
}

void AppController::apply_bake(Result<Bake> result, SessionModel solved) {
  std::string note = std::exchange(after_bake_, "");
  const bool show_rig = std::exchange(show_rig_after_bake_, false);
  if (!note.empty()) note += "; ";
  if (!result && result.error().code == Errc::cancelled) {
    cancelled_ = std::move(solved);
    model_.status = note + "bake cancelled: the clip is out of date";
    return;  // the old clip stays, marked stale
  }
  forget_bake();
  model_.clip_stale = false;
  if (!result) {
    model_.clip.reset();
    refresh_outputs();  // no clip: drops the rig motion so the viewport cannot show a stale take
    return report(result.error());
  }
  model_.clip = std::move(result->clip);
  baked_ = std::move(solved);
  const RefineReport& r = result->refine;
  if (r.shots == 0) return refresh_outputs();
  if (!r.note.empty()) log(LogLevel::info, "not refined: " + r.note);
  model_.status = "saved";
  refresh_outputs();
  if (show_rig) model_.show_rig = model_.rig_clip.has_value();
  say_after_bake(note + "refined " + std::to_string(r.kept) + " of " + std::to_string(r.shots) + " shots");
}

void AppController::forget_bake() {
  baked_.reset();
  cancelled_.reset();
}

void AppController::refresh_outputs() {
  rebake_rig();
  rescore();
  if (!model_.clip) return;
  if (auto w = still_subject_warning(*model_.project->detections(), model_.project->session()); !w.empty()) model_.status = w;
}

void AppController::drop_clip() {
  forget_bake();
  model_.clip_stale = false;
  model_.clip.reset();
  model_.scores.reset();
  model_.scores_error.clear();
  model_.playback = {};
}

void AppController::rescore() {
  model_.scores.reset();
  model_.scores_error.clear();
  if (!model_.clip || !baked_) return;  // no baked_: a loose file, or new detections
  std::optional<RigMotion> rig;
  if (model_.rig_clip && model_.bone_map) rig = RigMotion{*model_.rig_clip, {model_.bone_map->rig_bone.begin(), model_.bone_map->rig_bone.end()}};
  auto scores = guarded([&] { return score_clip(*model_.project->detections(), *baked_, *model_.clip, rig ? &*rig : nullptr); });
  model_.scores_error = scores ? "" : scores.error().message;
  if (scores) model_.scores = std::move(*scores);
  else log(LogLevel::warn, "no scores: " + model_.scores_error);
}

void AppController::rebake_rig() {
  model_.rig.reset();
  model_.bone_map.reset();
  model_.rig_clip.reset();
  const SessionModel& s = model_.project->session();
  model_.show_rig = model_.show_rig && !s.rig_path.empty() && model_.clip;
  const auto t0 = std::chrono::steady_clock::now();
  auto rig = s.rig_path.empty() ? Result<Rig>(std::unexpected(Error{})) : load_fbx(s.rig_path);
  if (!s.rig_path.empty())
    log(LogLevel::debug, "rig read in " + std::to_string(seconds_since(t0)) + " s: " +
                             (rig ? std::to_string(rig->names.size()) + " bones" : "failed: " + rig.error().message));
  if (rig) model_.rig = std::move(*rig);
  load_rig_mesh();
  refresh_materials();
  if (s.rig_path.empty()) return;
  if (!rig) return report(rig.error());
  // Keep the rig and its mapping even when a later step fails, so the Rig panel stays up to fix it.
  const BoneMap automatic = map_bones(*model_.rig);
  auto map = apply_fixes(automatic, *model_.rig, s.bone_fixes);
  model_.bone_map = map ? *map : automatic;
  if (!map) return report(map.error());
  if (!model_.clip) return;
  auto clip = retarget(*model_.clip, *model_.rig, *map);
  if (!clip) {
    model_.show_rig = false;
    return report(clip.error());
  }
  model_.rig_clip = std::move(*clip);
  if (map->ambiguous) model_.status = "check the bone mapping in the Rig panel";
}

void AppController::load_rig_mesh() {
  const std::string path = model_.rig ? model_.project->session().rig_path : std::string();
  if (path == mesh_path_) return;
  mesh_path_ = path;
  model_.rig_mesh.reset();
  model_.texture_candidates.clear();
  images_.clear();
  found_textures_.clear();
  ++model_.mesh_version;
  if (path.empty()) return;
  const auto t0 = std::chrono::steady_clock::now();
  auto mesh = load_fbx_mesh(path, *model_.rig);
  if (!mesh) return report(mesh.error());  // the rig still works without its preview mesh
  log(LogLevel::info, "rig mesh read in " + std::to_string(seconds_since(t0)) + " s: " + std::to_string(mesh->positions.size()) +
                          " corners, " + std::to_string(mesh->parts.size()) + " parts, " + std::to_string(mesh->materials.size()) + " materials");
  model_.rig_mesh = std::move(*mesh);
  const std::filesystem::path dir = std::filesystem::path(path).parent_path();
  model_.texture_candidates = texture_candidates(dir);
  // Searched once per load, not per command: the folder may be large.
  for (const RigMaterial& m : model_.rig_mesh->materials) {
    const auto f = find_texture(dir, texture_file_name(m.texture));
    found_textures_.push_back(f ? f->string() : std::string());
  }
}

void AppController::refresh_materials() {
  std::vector<MaterialView> views;
  std::vector<std::shared_ptr<const RgbaImage>> textures;
  std::map<std::string, std::shared_ptr<const RgbaImage>> used;
  if (model_.rig_mesh) {
    const SessionModel& s = model_.project->session();
    for (std::size_t i = 0; i < model_.rig_mesh->materials.size(); ++i) {
      const RigMaterial& m = model_.rig_mesh->materials[i];
      MaterialView v{m.name, m.color, {}, false, false, false};
      std::optional<std::string> texture;
      for (const MaterialOverride& o : s.material_overrides) {
        if (o.material != m.name) continue;
        v.overridden = true;
        texture = o.texture;
        if (o.color) v.color = *o.color;
      }
      if (texture) v.texture_path = *texture;
      else v.texture_path = found_textures_[i];
      std::error_code ec;
      v.found = !v.texture_path.empty() && std::filesystem::is_regular_file(v.texture_path, ec);
      std::shared_ptr<const RgbaImage> image;
      if (v.found) {
        auto [it, fresh] = images_.try_emplace(v.texture_path);
        if (fresh) {
          auto img = load_image(v.texture_path);
          if (img) it->second = std::make_shared<const RgbaImage>(std::move(*img));
          log(img ? LogLevel::debug : LogLevel::warn,
              "texture " + v.texture_path + " for '" + m.name + "': " +
                  (img ? std::to_string(img->width) + "x" + std::to_string(img->height) : "unreadable: " + img.error().message));
        }
        image = it->second;
        used.emplace(v.texture_path, image);
      }
      v.readable = image != nullptr;
      views.push_back(std::move(v));
      textures.push_back(std::move(image));
    }
  }
  images_ = std::move(used);  // drop images no material shows any more
  if (views == model_.materials) return;
  log(LogLevel::debug, "materials refreshed: " + std::to_string(views.size()));
  model_.materials = std::move(views);
  model_.textures = std::move(textures);
  ++model_.mesh_version;
}

void AppController::set_material_texture(std::string material, std::string path) {
  action("set_material_texture '" + material + "' -> '" + path + "'");
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_material_texture(model_.project->session(), std::move(material), std::move(path))));
}

void AppController::set_material_color(std::string material, Vec3 rgb) {
  action("set_material_color '" + material + "' " + std::to_string(rgb.x) + " " + std::to_string(rgb.y) + " " + std::to_string(rgb.z));
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_material_color(model_.project->session(), std::move(material), rgb)));
}

void AppController::load_rig(const std::filesystem::path& fbx) {
  action("load_rig " + fbx.string());
  if (!model_.project || refuse_if_busy()) return;
  std::error_code ec;
  const std::string path = fbx.empty() ? std::string() : std::filesystem::absolute(fbx, ec).string();  // empty clears
  mesh_path_.clear();  // an explicit Load re-reads the mesh: the file may have been re-exported over the same path
  after_command(model_.project->commands().execute(make_set_rig(model_.project->session(), path)));
  model_.show_rig = model_.rig_clip.has_value();
  show_rig_after_bake_ = model_.busy;
}

void AppController::map_bone(int canonical, std::string rig_name) {
  action("map_bone " + std::to_string(canonical) + " -> '" + rig_name + "'");
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_map_bone(model_.project->session(), {canonical, std::move(rig_name)})));
}

void AppController::after_command(const Result<void>& r) {
  if (!r) return report(r.error());
  if (auto s = model_.project->save(); !s) return report(s.error());
  model_.status = "saved";
  rebake();
}

void AppController::select_subject(SubjectChoice c) {
  action("select_subject frame=" + std::to_string(c.frame) + " index=" + std::to_string(c.index));
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_select_subject(model_.project->session(), c)));
}

void AppController::set_subject_height(float metres) {
  action("set_subject_height " + std::to_string(metres));
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_subject_height(model_.project->session(), metres)));
}

void AppController::set_hold_deg(float deg) {
  action("set_hold_deg " + std::to_string(deg));
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_hold_deg(model_.project->session(), deg)));
}

void AppController::set_contact(ContactOverride o) {
  action("set_contact foot=" + std::to_string(static_cast<int>(o.foot)) + " frames=" + std::to_string(o.first) + ".." + std::to_string(o.last) + " planted=" + std::to_string(o.planted));
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_contact(model_.project->session(), o)));
}

void AppController::set_refine(bool on) {
  action(std::string("set_refine ") + (on ? "1" : "0"));
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_refine(model_.project->session(), on)));
}

void AppController::undo() {
  action("undo");
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().undo());
}

void AppController::redo() {
  action("redo");
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().redo());
}

void AppController::export_clip(std::string_view name) {
  action("export_clip " + std::string(name));
  if (!model_.project || !model_.clip) {
    model_.status = "nothing to export";
    return;
  }
  if (model_.clip_stale) {
    model_.status = std::string("the clip is out of date: ") + (model_.busy ? "wait for the bake" : "press Bake again");
    return;
  }
  if (name.empty() || name.front() == '.' || name.find_first_of("/\\") != std::string_view::npos)
    return report(make_error(Errc::invalid_argument, "export name must be a plain file name"));
  if (!model_.project->session().rig_path.empty() && !model_.rig_clip)
    return report(make_error(Errc::invalid_argument, "the rig could not be retargeted; fix the mapping or clear the rig before exporting"));
  std::optional<RigMotion> rig;
  if (model_.rig_clip && model_.bone_map) rig = RigMotion{*model_.rig_clip, {model_.bone_map->rig_bone.begin(), model_.bone_map->rig_bone.end()}};
  auto bytes = encode_clip(*model_.clip, {}, rig ? &*rig : nullptr);
  if (!bytes) return report(bytes.error());
  const auto path = model_.project->export_path(name);
  if (auto r = write_file_atomic(path, *bytes); !r) return report(r.error());
  model_.status = "exported " + path.string();
}

void AppController::open_chaos(const std::filesystem::path& file) {
  action("open_chaos " + file.string());
  if (refuse_if_busy()) return;
  auto bytes = read_file(file);
  if (!bytes) return report(bytes.error());
  auto clip = decode_clip(*bytes);
  if (!clip) return report(clip.error());
  drop_clip();
  model_.clip = std::move(*clip);
  model_.status = "opened " + file.string();
}

void AppController::advance_playback(double dt_s) {
  Playback& pb = model_.playback;
  if (!pb.playing || !model_.clip || model_.clip->frames() == 0) return;
  const double end = clip_end_s(*model_.clip);
  pb.time_s += dt_s * pb.speed;
  if (pb.time_s > end) pb.time_s = model_.clip->start_s;  // loop
}

void AppController::tick(double dt_s) {
  advance_playback(dt_s);
  std::optional<std::function<void()>> done;
  {
    std::lock_guard lock(slot_mutex_);
    done.swap(slot_);
  }
  if (done) {
    if (worker_.joinable()) worker_.join();
    log(LogLevel::info, "job finished in " + std::to_string(seconds_since(job_started_)) + " s");
    model_.busy = false;
    (*done)();  // may start the next job
  }
  // Every status the user sees, once, as it changes.
  if (model_.status != logged_status_) {
    logged_status_ = model_.status;
    log(LogLevel::info, "status: " + logged_status_);
  }
}

}  // namespace chaos
