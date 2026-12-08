#include "project/project.h"

#include "core/file_io.h"
#include "core/hash.h"
#include "core/log.h"

#include <map>
#include <sstream>
#include <vector>

namespace chaos {
namespace {

namespace fs = std::filesystem;

constexpr const char* kManifest = "project.chaosproj";
constexpr const char* kDetections = "detections.bin";
constexpr const char* kLog = "commands.log";

std::span<const std::byte> as_bytes(const std::string& s) {
  return {reinterpret_cast<const std::byte*>(s.data()), s.size()};
}

Result<std::string> read_text(const fs::path& p) {
  auto bytes = read_file(p);
  if (!bytes) return std::unexpected(bytes.error());
  return std::string(reinterpret_cast<const char*>(bytes->data()), bytes->size());
}

std::vector<std::string> lines_of(const std::string& text) {
  std::vector<std::string> out;
  std::istringstream in(text);
  for (std::string line; std::getline(in, line);)
    if (!line.empty()) out.push_back(line);
  return out;
}

}  // namespace

Result<std::unique_ptr<Project>> Project::create(const fs::path& dir, const fs::path& source) {
  std::error_code ec;
  if (fs::exists(dir, ec) && !fs::is_empty(dir, ec))
    return std::unexpected(make_error(Errc::invalid_argument, "project folder is not empty: '" + dir.string() + "'"));
  auto hash = hash_file(source);
  if (!hash) return std::unexpected(hash.error());
  if (!fs::create_directories(dir / "exports", ec) && ec)
    return std::unexpected(make_error(Errc::io, "cannot create '" + dir.string() + "': " + ec.message()));

  std::unique_ptr<Project> p(new Project());
  p->dir_ = dir;
  p->source_ = fs::absolute(source, ec);
  p->source_hash_ = *hash;
  if (auto r = p->save(); !r) return std::unexpected(r.error());
  return p;
}

Result<std::unique_ptr<Project>> Project::open(const fs::path& dir) {
  auto text = read_text(dir / kManifest);
  if (!text) return std::unexpected(text.error());
  std::map<std::string, std::string> kv;
  for (const auto& line : lines_of(*text)) {
    const size_t tab = line.find('\t');
    if (tab != std::string::npos) kv[line.substr(0, tab)] = line.substr(tab + 1);  // unknown keys are ignored
  }
  if (!kv.contains("source") || !kv.contains("source_hash"))
    return std::unexpected(make_error(Errc::invalid_argument, "project manifest lacks source or source_hash"));

  std::unique_ptr<Project> p(new Project());
  p->dir_ = dir;
  p->source_ = kv["source"];
  p->source_hash_ = kv["source_hash"];
  if (auto hash = hash_file(p->source_)) {
    if (*hash != p->source_hash_)
      log(LogLevel::warn, "source video changed since the last save: '" + p->source_.string() + "'");
    p->source_hash_ = *hash;
  } else {
    p->source_missing_ = true;
    log(LogLevel::warn, "source video not found: '" + p->source_.string() + "'; cached detections still usable");
  }
  std::error_code ec;
  fs::create_directories(dir / "exports", ec);

  if (auto r = p->load_detections(); !r) return std::unexpected(r.error());

  if (fs::exists(dir / kLog, ec)) {
    auto log_text = read_text(dir / kLog);
    if (!log_text) return std::unexpected(log_text.error());
    const std::vector<std::string> lines = lines_of(*log_text);
    const CommandRegistry reg = make_session_registry(p->session_);
    if (auto r = CommandStack::replay(lines, reg, p->commands_); !r)
      return std::unexpected(make_error(r.error().code, "commands.log: " + r.error().message));
  }
  return p;
}

Result<void> Project::load_detections() {
  std::error_code ec;
  if (!fs::exists(dir_ / kDetections, ec)) return {};
  auto bytes = read_file(dir_ / kDetections);
  if (!bytes) return std::unexpected(bytes.error());
  auto cache = decode_detections(*bytes);
  if (!cache) {
    log(LogLevel::warn, "detection cache unreadable (" + cache.error().message + "); analysis will run again");
    return {};
  }
  if (cache->source_hash != source_hash_) {
    stale_ = true;
    log(LogLevel::warn, "cached detections belong to a different video; analysis will run again");
    return {};
  }
  detections_ = std::move(*cache);
  return {};
}

Result<void> Project::save() {
  const std::string manifest =
      "format\t1\nsource\t" + source_.string() + "\nsource_hash\t" + source_hash_ + "\n";
  if (auto r = write_file_atomic(dir_ / kManifest, as_bytes(manifest)); !r) return r;
  std::string log_text;
  for (const auto& line : commands_.log()) log_text += line + "\n";
  return write_file_atomic(dir_ / kLog, as_bytes(log_text));
}

Result<void> Project::store_detections(const DetectionCache& cache) {
  if (auto r = write_file_atomic(dir_ / kDetections, encode_detections(cache)); !r) return r;
  detections_ = cache;
  stale_ = false;
  return {};
}

fs::path Project::export_path(std::string_view name) const { return dir_ / "exports" / (std::string(name) + ".chaos"); }

}  // namespace chaos
