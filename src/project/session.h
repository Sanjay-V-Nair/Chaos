#pragma once

// The user's editable choices for one project. Every change goes through a command so it is
// undoable and lands in the project's command log.

#include "command/command_stack.h"
#include "pose2d/subject_track.h"

#include <memory>
#include <optional>

namespace chaos {

inline constexpr float kMinSubjectHeight = 0.5f;
inline constexpr float kMaxSubjectHeight = 2.5f;

struct SessionModel {
  float subject_height_m = 1.75f;
  std::optional<SubjectChoice> subject;
};

// "set_subject_height", params e.g. "1.82"
std::unique_ptr<Command> make_set_subject_height(SessionModel& m, float metres);
// "select_subject", params "<frame> <index>"
std::unique_ptr<Command> make_select_subject(SessionModel& m, SubjectChoice c);
// "clear_subject", no params
std::unique_ptr<Command> make_clear_subject(SessionModel& m);
CommandRegistry make_session_registry(SessionModel& m);

}  // namespace chaos
