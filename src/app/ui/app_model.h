#pragma once

#include "codec/clip_codec.h"
#include "project/analyze.h"
#include "project/project.h"
#include "rig/bone_map.h"

#include <atomic>
#include <memory>
#include <optional>
#include <cstdint>
#include <string>
#include <vector>

namespace chaos {

struct Playback {
  double time_s = 0;
  bool playing = false;
  float speed = 1.0f;
};

// One decoded video frame for the video view, downscaled.
struct VideoStill {
  static constexpr int kMaxSide = 960;  // fits the video view's fixed-size texture
  std::uint64_t id = 0;                 // changes with every decode, so the view knows to re-upload
  std::uint32_t frame = 0;
  int width = 0, height = 0;
  float scale = 1;                // still pixels per source pixel
  std::vector<std::uint8_t> rgba;  // width × height × 4
};

// Everything the panels show. Written only on the main thread, except `progress` (worker) and `busy`.
struct AppModel {
  std::unique_ptr<Project> project;
  std::optional<Clip> clip;  // what the viewport shows
  Playback playback;
  std::string status;  // last message for the status bar
  std::atomic<bool> busy{false};
  Progress progress;
  std::optional<VideoStill> still;  // frame shown in the video view
  std::optional<Rig> rig;           // the session's FBX rig, loaded on bake
  std::optional<BoneMap> bone_map;  // automatic mapping with the session's fixes
  std::optional<Clip> rig_clip;     // clip retargeted onto the rig
  bool show_rig = false;            // viewport draws rig_clip instead of clip
};

}  // namespace chaos
