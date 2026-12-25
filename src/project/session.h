#pragma once

// The user's editable choices for one project. Every change goes through a command so it is
// undoable and lands in the project's command log.

#include "command/command_stack.h"
#include "pose2d/subject_track.h"
#include "solve/contact_types.h"
#include "rig/bone_map.h"
#include "solve/solve_clip.h"

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <optional>
#include <vector>

namespace chaos {

inline constexpr float kMinSubjectHeight = 0.5f;
inline constexpr float kMaxSubjectHeight = 2.5f;

// A box the user drew around the subject on one frame (image pixels x1, y1, x2, y2).
struct SubjectBox {
  std::uint32_t frame;
  std::array<float, 4> box;
  bool operator==(const SubjectBox&) const = default;
};

// The user's change to one FBX material, for the viewport preview only.
struct MaterialOverride {
  std::string material;
  std::optional<std::string> texture;  // image path; "" = no texture
  std::optional<Vec3> color;           // base colour, each 0..1
  bool operator==(const MaterialOverride&) const = default;
};

struct SessionModel {
  float subject_height_m = 1.75f;
  std::optional<SubjectChoice> subject;
  std::vector<ContactOverride> contact_overrides;  // applied in order after detection
  bool full_body = false;  // false: only bones seen in the video move; true: unseen parts keep the network's guess
  std::vector<SubjectBox> subject_boxes;  // sorted by frame, at most one per frame
  float hold_deg = kHoldDeg;              // 0..kMaxHoldDeg; 0 turns holding still bones off
  bool refine = false;                    // move the solved pose onto the 2D joints, see SolveSettings
  std::string rig_path;                   // the user's FBX rig; empty = none
  std::vector<BoneFix> bone_fixes;        // corrections to the automatic bone map, one per canonical bone
  std::vector<MaterialOverride> material_overrides;  // one per material, of the session's rig
  bool operator==(const SessionModel&) const = default;
};

// "set_subject_height", params e.g. "1.82"
std::unique_ptr<Command> make_set_subject_height(SessionModel& m, float metres);
// "select_subject", params "<frame> <index>"
std::unique_ptr<Command> make_select_subject(SessionModel& m, SubjectChoice c);
// "clear_subject", no params
std::unique_ptr<Command> make_clear_subject(SessionModel& m);
// "set_contact", params "<L|R> <first> <last> <0|1>"; first ≤ last
std::unique_ptr<Command> make_set_contact(SessionModel& m, ContactOverride o);
// "set_full_body", params "0" or "1"
std::unique_ptr<Command> make_set_full_body(SessionModel& m, bool on);
// "set_hold_deg", params e.g. "6"; 0..kMaxHoldDeg
std::unique_ptr<Command> make_set_hold_deg(SessionModel& m, float deg);
// "set_refine", params "0" or "1"
std::unique_ptr<Command> make_set_refine(SessionModel& m, bool on);
// "set_rig", params: the FBX path (may hold spaces; empty clears). Clears the bone fixes and material overrides,
// which belong to a rig.
std::unique_ptr<Command> make_set_rig(SessionModel& m, std::string path);
// "map_bone", params "<canonical bone name> <rig bone name, may hold spaces | ->"; replaces a fix for the same bone
std::unique_ptr<Command> make_map_bone(SessionModel& m, BoneFix fix);
// "set_material_texture", params "<material>\t<image path | ->" (both may hold spaces); "" path = no texture
std::unique_ptr<Command> make_set_material_texture(SessionModel& m, std::string material, std::string path);
// "set_material_color", params "<material>\t<r> <g> <b>", each 0..1
std::unique_ptr<Command> make_set_material_color(SessionModel& m, std::string material, Vec3 rgb);
// "add_subject_box", params "<frame> <x1> <y1> <x2> <y2>"; replaces a box on the same frame
std::unique_ptr<Command> make_add_subject_box(SessionModel& m, SubjectBox b);
// "clear_subject_boxes", no params
std::unique_ptr<Command> make_clear_subject_boxes(SessionModel& m);

// The subject's box on `frame`: linear between the surrounding keys, nullopt before the first or after the last.
std::optional<std::array<float, 4>> box_at(std::span<const SubjectBox> keys, std::uint32_t frame);

CommandRegistry make_session_registry(SessionModel& m);

}  // namespace chaos
