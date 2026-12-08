#pragma once

// A project folder:
//   project.chaosproj   manifest, "key\tvalue" lines (format, source, source_hash)
//   detections.bin      cached 2D detections (re-opening never re-runs inference)
//   commands.log        the session's command log, replayed on open
//   exports/            baked .chaos files

#include "command/command_stack.h"
#include "pose2d/detections_io.h"
#include "project/session.h"

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace chaos {

class Project {
 public:
  // `dir` must not exist or be empty; `source` must be readable.
  static Result<std::unique_ptr<Project>> create(const std::filesystem::path& dir, const std::filesystem::path& source);
  static Result<std::unique_ptr<Project>> open(const std::filesystem::path& dir);
  Project(const Project&) = delete;
  Project& operator=(const Project&) = delete;

  Result<void> save();  // manifest + command log, atomic
  Result<void> store_detections(const DetectionCache& cache);

  const std::optional<DetectionCache>& detections() const { return detections_; }  // nullopt if absent or stale
  bool detections_stale() const { return stale_; }
  bool source_missing() const { return source_missing_; }
  const std::filesystem::path& dir() const { return dir_; }
  const std::filesystem::path& source() const { return source_; }
  const std::string& source_hash() const { return source_hash_; }
  SessionModel& session() { return session_; }
  const SessionModel& session() const { return session_; }
  CommandStack& commands() { return commands_; }
  std::filesystem::path export_path(std::string_view name) const;

 private:
  Project() = default;
  Result<void> load_detections();

  std::filesystem::path dir_;
  std::filesystem::path source_;
  std::string source_hash_;
  SessionModel session_;
  CommandStack commands_;
  std::optional<DetectionCache> detections_;
  bool stale_ = false;
  bool source_missing_ = false;
};

}  // namespace chaos
