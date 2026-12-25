#pragma once

// The solve chain (spec §8.4): learned lift (reject → fill → resample → filter, per shot) → rotations → contacts →
// foot lock.

#include "core/error.h"
#include "pose2d/pose_types.h"
#include "solve/contacts.h"
#include "solve/refine.h"
#include "solve/rotations.h"

#include <optional>
#include <span>
#include <vector>

namespace chaos {

inline constexpr float kHoldDeg = 4;      // sway allowed around a held pose for a bone seen at confidence 1
inline constexpr float kMaxHoldDeg = 20;  // largest user override

struct SolveSettings {
  float height_m = 1.75f;
  float min_score = 0.3f;
  std::vector<ContactOverride> contact_overrides;
  // false: a bone moves only where its joint and its child's joint are seen (2D score >= 0.3); elsewhere it
  // fades to the rest pose with confidence 0, and a foot plants only while ankle and toes are seen.
  bool full_body = false;
  float hold_deg = kHoldDeg;  // see hold_still_bones; 0 turns holding off
  bool refine = false;  // move each shot onto the 2D joints (solve/refine.h) and keep it where keep_refined says so
  SolveHooks hooks;     // for refine, the slow part; cancel makes solve_clip return Errc::cancelled
};

struct RefineReport {
  int shots = 0, kept = 0;  // 0 shots: refine is off
  std::string note;         // why shots stayed unrefined; "" when all were kept
};

struct SolvedClip {
  BodyAnim anim;
  Contacts contacts;
  bool camera_moving = false;
  RefineReport refine;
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

// Median 2D distance of the seen joints from the posed ones, % of the box side; views are per frame. 0 when none are seen.
float median_error_pct(const BodyAnim& anim, const Camera& cam, std::span<const FrameView> views);

// What refining may not make worse, over one shot.
struct ShotQuality {
  float err_pct;  // median 2D error over the seen joints, % of the box side
  float jitter_p95_deg, skate_m;
  int flips;
};
// True when the 2D error falls, jitter rises by at most 10% (or 0.1°, so near-still shots are not rejected), foot
// skate by at most 2 mm, and flips do not rise.
bool keep_refined(const ShotQuality& before, const ShotQuality& after);

// Holds a bone on one pose where it only sways: a run of at least a third of a second (within one shot) whose
// frames stay within hold_deg / confidence (confidence clamped to 0.25..1) of the run's mean and whose two halves
// differ by less than half that, so a slow sweep is kept. The hold blends in and out over 3 frames.
// hold_deg <= 0 leaves the animation unchanged.
void hold_still_bones(BodyAnim& anim, float hold_deg = kHoldDeg);

// True when the camera pans: in at least half of the consecutive 3D frame pairs within a shot, the line of sight
// to the hip centre turns by more than 0.5° about the camera's vertical axis and the shoulder line turns by the
// same angle (within half of it), as the whole scene does under a camera rotation. A walking subject turns the
// line of sight but not the shoulders. Camera translation (dolly, crane) is not detected.
bool camera_moving(std::span<const std::optional<Pose2D>> track, std::span<const int> cuts);

}  // namespace chaos
