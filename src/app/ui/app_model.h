#pragma once

#include "app/image_file.h"
#include "codec/clip_codec.h"
#include "project/analyze.h"
#include "project/project.h"
#include "solve/score.h"
#include "rig/bone_map.h"
#include "rig/rig_mesh.h"

#include <atomic>
#include <memory>
#include <optional>
#include <cstdint>
#include <filesystem>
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

// One FBX material as the Materials window shows it, with the session's overrides applied.
struct MaterialView {
  std::string name;
  Vec3 color;
  std::string texture_path;  // resolved image file, "" = none
  bool found = false;        // texture_path exists
  bool readable = false;     // and decoded
  bool overridden = false;   // the session changes this material
  bool operator==(const MaterialView&) const = default;
};

// Everything the panels show. Written only on the main thread, except `progress` (worker) and `busy`.
struct AppModel {
  std::unique_ptr<Project> project;
  std::optional<Clip> clip;  // what the viewport shows
  std::optional<ClipScores> scores;  // clip and rig_clip against the video; empty when there is no video behind them
  bool clip_stale = false;           // the clip does not match the session: a bake is running or was cancelled
  std::string scores_error;          // why scores is empty, "" = nothing to score
  Playback playback;
  std::string status;  // last message for the status bar
  std::atomic<bool> busy{false};
  Progress progress;
  std::optional<VideoStill> still;  // frame shown in the video view
  std::optional<Rig> rig;           // the session's FBX rig, loaded on bake
  std::optional<BoneMap> bone_map;  // automatic mapping with the session's fixes
  std::optional<Clip> rig_clip;     // clip retargeted onto the rig
  bool show_rig = false;            // viewport draws rig_clip instead of clip
  bool show_mesh = true;            // draw the rig mesh while show_rig
  std::optional<RigMesh> rig_mesh;  // the rig's meshes, view-only
  std::vector<MaterialView> materials;              // by RigMesh material index
  std::vector<std::shared_ptr<const RgbaImage>> textures;  // decoded texture per material, null = none or unreadable
  std::vector<std::filesystem::path> texture_candidates;  // image files under the rig's folder
  std::uint64_t mesh_version = 0;   // changes whenever rig_mesh, materials or textures change
};

}  // namespace chaos
