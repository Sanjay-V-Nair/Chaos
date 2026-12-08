#pragma once

#include "codec/clip_v0.h"
#include "project/analyze.h"
#include "project/project.h"

#include <atomic>
#include <memory>
#include <optional>
#include <string>

namespace chaos {

struct Playback {
  double time_s = 0;
  bool playing = false;
  float speed = 1.0f;
};

// Everything the panels show. Written only on the main thread, except `progress` (worker) and `busy`.
struct AppModel {
  std::unique_ptr<Project> project;
  std::optional<ClipV0> clip;  // what the viewport shows
  Playback playback;
  std::string status;  // last message for the status bar
  std::atomic<bool> busy{false};
  Progress progress;
};

}  // namespace chaos
