#pragma once

// The solve chain (spec §8.4): learned lift (reject → fill → resample → filter, per shot) → rotations → contacts →
// foot lock.

#include "core/error.h"
#include "pose2d/pose_types.h"
#include "solve/contacts.h"
#include "solve/rotations.h"

#include <optional>
#include <span>
#include <vector>

namespace chaos {

struct SolveSettings {
  float height_m = 1.75f;
  float min_score = 0.3f;
  std::vector<ContactOverride> contact_overrides;
  // false: a bone moves only where its joint and its child's joint are seen (2D score >= 0.3); elsewhere it
  // fades to the rest pose with confidence 0, and a foot plants only while ankle and toes are seen.
  bool full_body = false;
};

struct SolvedClip {
  BodyAnim anim;
  Contacts contacts;
  bool camera_moving = false;
};

struct SolveMetrics {
  float foot_skate_m;
  int flips;             // frames where any bone's local rotation changes by > 30° from the previous frame
  float jitter_p95_deg;  // p95 over bones and frames of |angle(q[f−1], q[f]) − angle(q[f], q[f+1])|
  bool camera_moving;    // see camera_moving()
};

// cuts: ascending source-frame indices where a new camera shot starts.
Result<SolvedClip> solve_clip(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              std::span<const int> cuts, const SolveSettings& settings);
SolveMetrics measure(const SolvedClip& clip);

// True when the camera pans: in at least half of the consecutive 3D frame pairs within a shot, the line of sight
// to the hip centre turns by more than 0.5° about the camera's vertical axis and the shoulder line turns by the
// same angle (within half of it), as the whole scene does under a camera rotation. A walking subject turns the
// line of sight but not the shoulders. Camera translation (dolly, crane) is not detected.
bool camera_moving(std::span<const std::optional<Pose2D>> track, std::span<const int> cuts);

}  // namespace chaos
