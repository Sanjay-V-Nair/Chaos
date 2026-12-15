#include "app/ui/app_controller.h"

#include "core/file_io.h"
#include "project/session.h"
#include "rig/fbx_import.h"
#include "rig/retarget.h"
#include "rig/texture_find.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace chaos {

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
  model_.still.reset();
  still_decoder_.reset();
  model_.status = "project created: press Analyse";
}

void AppController::open_project(const std::filesystem::path& dir) {
  if (refuse_if_busy()) return;
  auto p = Project::open(dir);
  if (!p) return report(p.error());
  model_.project = std::move(*p);
  model_.clip.reset();
  model_.playback = {};
  model_.still.reset();
  still_decoder_.reset();
  if (!model_.project->detections()) {
    model_.status = model_.project->detections_stale() ? "source changed: press Analyse" : "no analysis yet: press Analyse";
    return;
  }
  model_.status = "opened project, cached analysis reused";
  rebake();
}

void AppController::start_job(std::string status, Job job) {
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
  worker_ = std::thread([this, job = std::move(job)] {
    auto run = [&]() -> Result<DetectionCache> {
      auto pose = PoseEstimator::create(models_);
      if (!pose) return std::unexpected(pose.error());
      auto body = BodyEstimator::create(models_.body);
      if (!body) return std::unexpected(body.error());
      return job(**pose, **body);
    };
    auto result = guarded(run);
    std::lock_guard lock(slot_mutex_);
    slot_ = std::move(result);
  });
}

void AppController::start_analysis(bool deep) {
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
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_add_subject_box(model_.project->session(), b)));
}

void AppController::clear_subject_boxes() {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_clear_subject_boxes(model_.project->session())));
}

void AppController::show_frame(std::uint32_t frame) {
  if (!model_.project || (model_.still && model_.still->frame == frame)) return;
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
  if (model_.busy) model_.progress.cancel = true;
}

void AppController::apply_analysis(Result<DetectionCache> result) {
  model_.busy = false;
  if (!result) return report(result.error());
  if (auto r = model_.project->store_detections(*result); !r) return report(r.error());
  if (box_job_) {
    const SubjectChoice first{model_.project->session().subject_boxes.front().frame, 0};
    after_command(model_.project->commands().execute(make_select_subject(model_.project->session(), first)));
    if (model_.status == "saved") model_.status = "boxes tracked";
    return;
  }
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
    rebake_rig();  // no clip: drops the rig motion so the viewport cannot show a stale take
    return report(clip.error());
  }
  model_.clip = std::move(*clip);
  rebake_rig();
  if (auto w = still_subject_warning(*model_.project->detections(), model_.project->session()); !w.empty()) model_.status = w;
}

void AppController::rebake_rig() {
  model_.rig.reset();
  model_.bone_map.reset();
  model_.rig_clip.reset();
  const SessionModel& s = model_.project->session();
  model_.show_rig = model_.show_rig && !s.rig_path.empty() && model_.clip;
  auto rig = s.rig_path.empty() ? Result<Rig>(std::unexpected(Error{})) : load_fbx(s.rig_path);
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
  auto mesh = load_fbx_mesh(path, *model_.rig);
  if (!mesh) return report(mesh.error());  // the rig still works without its preview mesh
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
        if (fresh)
          if (auto img = load_image(v.texture_path)) it->second = std::make_shared<const RgbaImage>(std::move(*img));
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
  model_.materials = std::move(views);
  model_.textures = std::move(textures);
  ++model_.mesh_version;
}

void AppController::set_material_texture(std::string material, std::string path) {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_material_texture(model_.project->session(), std::move(material), std::move(path))));
}

void AppController::set_material_color(std::string material, Vec3 rgb) {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_material_color(model_.project->session(), std::move(material), rgb)));
}

void AppController::load_rig(const std::filesystem::path& fbx) {
  if (!model_.project || refuse_if_busy()) return;
  std::error_code ec;
  const std::string path = fbx.empty() ? std::string() : std::filesystem::absolute(fbx, ec).string();  // empty clears
  mesh_path_.clear();  // an explicit Load re-reads the mesh: the file may have been re-exported over the same path
  after_command(model_.project->commands().execute(make_set_rig(model_.project->session(), path)));
  model_.show_rig = model_.rig_clip.has_value();
}

void AppController::map_bone(int canonical, std::string rig_name) {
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
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_select_subject(model_.project->session(), c)));
}

void AppController::set_subject_height(float metres) {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_subject_height(model_.project->session(), metres)));
}

void AppController::set_hold_deg(float deg) {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_hold_deg(model_.project->session(), deg)));
}

void AppController::set_contact(ContactOverride o) {
  if (!model_.project || refuse_if_busy()) return;
  after_command(model_.project->commands().execute(make_set_contact(model_.project->session(), o)));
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
  auto bytes = read_file(file);
  if (!bytes) return report(bytes.error());
  auto clip = decode_clip(*bytes);
  if (!clip) return report(clip.error());
  model_.clip = std::move(*clip);
  model_.playback = {};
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
