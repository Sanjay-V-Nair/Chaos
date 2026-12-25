#include "app/bake_cli.h"

#include "project/score_session.h"

#include "codec/clip_codec.h"
#include "core/file_io.h"
#include "project/analyze.h"
#include "project/project.h"

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace chaos {
namespace {

namespace fs = std::filesystem;

int fail(const Error& e) {
  std::fprintf(stderr, "error: %s: %s\n", std::string(to_string(e.code)).c_str(), e.message.c_str());
  return 1;
}

int usage() {
  std::fprintf(stderr, "error: invalid_argument: usage: chaos_app --bake <video> <project_dir> <out.chaos> [--subject <index>] [--height <m>] [--full-body 0|1] [--hold-deg 0..20] [--refine 0|1] [--deep 1] [--box <frame>,<x1>,<y1>,<x2>,<y2>]... [--rig <file.fbx>]\n");
  return 1;
}

template <class T>
std::optional<T> parse(std::string_view s) {
  T v{};
  auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
  if (ec != std::errc{} || p != s.data() + s.size()) return std::nullopt;
  return v;
}

Result<std::unique_ptr<Project>> open_or_create(const fs::path& dir, const fs::path& video) {
  std::error_code ec;
  if (!fs::exists(dir / "project.chaosproj", ec)) return Project::create(dir, video);
  auto p = Project::open(dir);
  if (p && fs::absolute(video, ec) != (*p)->source())
    return std::unexpected(make_error(Errc::invalid_argument, "project '" + dir.string() + "' belongs to '" +
                                                                   (*p)->source().string() + "'"));
  return p;
}

Result<void> ensure_detections(Project& project, const PoseModelPaths& models, bool deep) {
  if (project.detections() && !deep) {
    std::printf("reused cached detections\n");
    return {};
  }
  auto pose = PoseEstimator::create(models);
  if (!pose) return std::unexpected(pose.error());
  auto body = BodyEstimator::create(models.body);
  if (!body) return std::unexpected(body.error());
  Progress progress;
  auto cache = analyze_video(project.source(), project.source_hash(), **pose, **body, progress, deep);
  if (!cache) return std::unexpected(cache.error());
  return project.store_detections(*cache);
}

// Median of the 2D error over the scored frames.
// Median over the frames of each frame's mean; Refine and Auto-tune use the median over all joints (solve_clip.h).
float median_frame_error_pct(const std::vector<std::optional<VideoScore>>& scores) {
  std::vector<float> e;
  for (const auto& s : scores)
    if (s) e.push_back(s->err_pct);
  if (e.empty()) return -1;
  std::nth_element(e.begin(), e.begin() + static_cast<std::ptrdiff_t>(e.size() / 2), e.end());
  return e[e.size() / 2];
}

// The second --eval line. False only when the clip itself cannot be baked.
bool print_scores(const Project& p) {
  auto clip = bake_clip(*p.detections(), p.session());
  auto rig = clip ? bake_rig(*clip, p.session()) : Result<std::optional<RigMotion>>(std::unexpected(clip.error()));
  if (!clip) {
    fail(clip.error());
    return false;
  }
  if (!rig) std::printf("rig: unavailable: %s\n", rig.error().message.c_str());
  const auto scores = score_clip(*p.detections(), p.session(), *clip, rig && *rig ? &**rig : nullptr);
  if (!scores) {
    std::printf("scores: unavailable: %s\n", scores.error().message.c_str());
    return true;
  }
  std::printf("video_match: %.1f err_pct: %.2f", mean_match(scores->video), median_frame_error_pct(scores->video));
  if (!scores->rig.empty()) std::printf(" rig_match: %.1f", mean_match(scores->rig));
  std::printf("\n");
  return true;
}

}  // namespace

int run_bake(int argc, char** argv, const PoseModelPaths& models) {
  if (argc < 5) return usage();
  const fs::path video = argv[2], dir = argv[3], out = argv[4];
  std::optional<std::uint32_t> subject;
  std::optional<float> height;
  std::optional<std::uint32_t> full_body;
  std::optional<float> hold_deg;
  std::optional<std::uint32_t> refine;
  bool deep = false;
  std::optional<fs::path> rig;
  std::vector<std::string> boxes;  // "<frame> <x1> <y1> <x2> <y2>", the add_subject_box params
  for (int i = 5; i + 1 < argc; i += 2) {
    const std::string_view flag = argv[i], value = argv[i + 1];
    if (flag == "--subject" && (subject = parse<std::uint32_t>(value))) continue;
    if (flag == "--height" && (height = parse<float>(value))) continue;
    if (flag == "--full-body" && (full_body = parse<std::uint32_t>(value)) && *full_body <= 1) continue;
    if (flag == "--hold-deg" && (hold_deg = parse<float>(value))) continue;
    if (flag == "--refine" && (refine = parse<std::uint32_t>(value)) && *refine <= 1) continue;
    if (flag == "--deep" && value == "1") {
      deep = true;
      continue;
    }
    if (flag == "--rig") {
      std::error_code ec;
      rig = fs::absolute(value, ec);
      continue;
    }
    if (flag == "--box") {
      boxes.emplace_back(value);
      std::replace(boxes.back().begin(), boxes.back().end(), ',', ' ');
      continue;
    }
    return usage();
  }
  if ((argc - 5) % 2 != 0) return usage();

  auto project = open_or_create(dir, video);
  if (!project) return fail(project.error());
  Project& p = **project;
  if (auto r = ensure_detections(p, models, deep); !r) return fail(r.error());

  if (height)
    if (auto r = p.commands().execute(make_set_subject_height(p.session(), *height)); !r) return fail(r.error());
  if (full_body)
    if (auto r = p.commands().execute(make_set_full_body(p.session(), *full_body == 1)); !r) return fail(r.error());
  if (rig && rig->string() != p.session().rig_path)
    if (auto r = p.commands().execute(make_set_rig(p.session(), rig->string())); !r) return fail(r.error());
  if (hold_deg)
    if (auto r = p.commands().execute(make_set_hold_deg(p.session(), *hold_deg)); !r) return fail(r.error());
  if (refine)
    if (auto r = p.commands().execute(make_set_refine(p.session(), *refine == 1)); !r) return fail(r.error());
  if (subject) {
    const auto& frames = p.detections()->frames;
    std::uint32_t first = 0;
    while (first < frames.size() && frames[first].empty()) ++first;
    if (auto r = p.commands().execute(make_select_subject(p.session(), {first, *subject})); !r) return fail(r.error());
  }
  if (!boxes.empty()) {
    auto reg = make_session_registry(p.session());
    if (auto r = p.commands().execute(make_clear_subject_boxes(p.session())); !r) return fail(r.error());
    for (const std::string& b : boxes) {
      auto cmd = reg.make("add_subject_box", b);
      if (!cmd) return fail(cmd.error());
      if (auto r = p.commands().execute(std::move(*cmd)); !r) return fail(r.error());
    }
    auto pose = PoseEstimator::create(models);
    if (!pose) return fail(pose.error());
    auto body = BodyEstimator::create(models.body);
    if (!body) return fail(body.error());
    Progress progress;
    auto tracked = track_boxes(p.source(), *p.detections(), p.session().subject_boxes, **pose, **body, progress);
    if (!tracked) return fail(tracked.error());
    if (auto r = p.store_detections(*tracked); !r) return fail(r.error());
    const SubjectChoice first{p.session().subject_boxes.front().frame, 0};
    if (auto r = p.commands().execute(make_select_subject(p.session(), first)); !r) return fail(r.error());
  }

  auto bake = bake_session(*p.detections(), p.session());
  if (!bake) return fail(bake.error());
  const Clip* clip = &bake->clip;
  if (const RefineReport& r = bake->refine; r.shots > 0)
    std::printf("refine: kept %d of %d shots%s%s\n", r.kept, r.shots, r.note.empty() ? "" : ": ", r.note.c_str());
  if (auto w = still_subject_warning(*p.detections(), p.session()); !w.empty()) std::printf("warning: %s\n", w.c_str());
  auto rig_motion = bake_rig(*clip, p.session());
  if (!rig_motion) return fail(rig_motion.error());
  if (*rig_motion) {
    int mapped = 0;
    for (std::int16_t m : (*rig_motion)->map) mapped += m >= 0;
    std::printf("rig: %zu bones, %d of %zu canonical bones mapped\n", (*rig_motion)->clip.bone_names.size(), mapped,
                (*rig_motion)->map.size());
  }
  auto bytes = encode_clip(*clip, {}, *rig_motion ? &**rig_motion : nullptr);
  if (!bytes) return fail(bytes.error());
  if (auto r = write_file_atomic(out, *bytes); !r) return fail(r.error());
  if (auto r = p.save(); !r) return fail(r.error());

  auto back = read_file(out);
  if (!back) return fail(back.error());
  auto decoded = decode_clip(*back);
  if (!decoded) return fail(decoded.error());
  std::printf("frames: %zu joints: %zu\n", decoded->frames(), decoded->bone_names.size());
  return 0;
}

int run_eval(int argc, char** argv, const PoseModelPaths& models) {
  std::optional<float> height;
  bool deep = false;
  bool ok = argc >= 4 && argc % 2 == 0;
  for (int i = 4; ok && i + 1 < argc; i += 2) {
    const std::string_view flag = argv[i], value = argv[i + 1];
    if (flag == "--height") ok = (height = parse<float>(value)).has_value();
    else if (flag == "--deep") ok = deep = value == "1";
    else ok = false;
  }
  if (!ok) {
    std::fprintf(stderr, "error: invalid_argument: usage: chaos_app --eval <video> <project_dir> [--height <m>] [--deep 1]\n");
    return 1;
  }
  auto project = open_or_create(argv[3], argv[2]);
  if (!project) return fail(project.error());
  Project& p = **project;
  if (auto r = ensure_detections(p, models, deep); !r) return fail(r.error());
  if (height)
    if (auto r = p.commands().execute(make_set_subject_height(p.session(), *height)); !r) return fail(r.error());
  if (auto r = p.save(); !r) return fail(r.error());

  auto solved = solve_session(*p.detections(), p.session());
  if (!solved) return fail(solved.error());
  const SolveMetrics m = measure(*solved);
  std::printf("frames: %zu skate_cm: %.2f flips: %d jitter_p95_deg: %.2f shots: %zu camera_moving: %s\n",
              solved->anim.local.size(), m.foot_skate_m * 100, m.flips, m.jitter_p95_deg, solved->anim.cuts.size() + 1,
              m.camera_moving ? "yes" : "no");
  return print_scores(p) ? 0 : 1;
}

}  // namespace chaos
