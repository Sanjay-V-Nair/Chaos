#include "app/bake_cli.h"

#include "codec/clip_v0.h"
#include "core/file_io.h"
#include "project/analyze.h"
#include "project/project.h"

#include <charconv>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>

namespace chaos {
namespace {

namespace fs = std::filesystem;

int fail(const Error& e) {
  std::fprintf(stderr, "error: %s: %s\n", std::string(to_string(e.code)).c_str(), e.message.c_str());
  return 1;
}

int usage() {
  std::fprintf(stderr, "error: invalid_argument: usage: chaos_app --bake <video> <project_dir> <out.chaos> [--subject <index>] [--height <m>]\n");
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

Result<void> ensure_detections(Project& project, const PoseModelPaths& models) {
  if (project.detections()) {
    std::printf("reused cached detections\n");
    return {};
  }
  auto pose = PoseEstimator::create(models);
  if (!pose) return std::unexpected(pose.error());
  Progress progress;
  auto cache = analyze_video(project.source(), project.source_hash(), **pose, progress);
  if (!cache) return std::unexpected(cache.error());
  return project.store_detections(*cache);
}

}  // namespace

int run_bake(int argc, char** argv, const PoseModelPaths& models) {
  if (argc < 5) return usage();
  const fs::path video = argv[2], dir = argv[3], out = argv[4];
  std::optional<std::uint32_t> subject;
  std::optional<float> height;
  for (int i = 5; i + 1 < argc; i += 2) {
    const std::string_view flag = argv[i], value = argv[i + 1];
    if (flag == "--subject" && (subject = parse<std::uint32_t>(value))) continue;
    if (flag == "--height" && (height = parse<float>(value))) continue;
    return usage();
  }
  if ((argc - 5) % 2 != 0) return usage();

  auto project = open_or_create(dir, video);
  if (!project) return fail(project.error());
  Project& p = **project;
  if (auto r = ensure_detections(p, models); !r) return fail(r.error());

  if (height)
    if (auto r = p.commands().execute(make_set_subject_height(p.session(), *height)); !r) return fail(r.error());
  if (subject) {
    const auto& frames = p.detections()->frames;
    std::uint32_t first = 0;
    while (first < frames.size() && frames[first].empty()) ++first;
    if (auto r = p.commands().execute(make_select_subject(p.session(), {first, *subject})); !r) return fail(r.error());
  }

  auto clip = bake_clip(*p.detections(), p.session());
  if (!clip) return fail(clip.error());
  auto bytes = encode_clip_v0(*clip);
  if (!bytes) return fail(bytes.error());
  if (auto r = write_file_atomic(out, *bytes); !r) return fail(r.error());
  if (auto r = p.save(); !r) return fail(r.error());

  auto back = read_file(out);
  if (!back) return fail(back.error());
  auto decoded = decode_clip_v0(*back);
  if (!decoded) return fail(decoded.error());
  std::printf("frames: %zu joints: %zu\n", decoded->times.size(), decoded->joint_names.size());
  return 0;
}

}  // namespace chaos
