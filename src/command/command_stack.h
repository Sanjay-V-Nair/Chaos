#pragma once

#include "command/command.h"

#include <span>
#include <vector>

namespace chaos {

// Undo/redo history plus a replayable text log.
// Log lines: "exec\t<name>\t<params>", "begin", "end", "undo", "redo".
class CommandStack {
 public:
  Result<void> execute(std::unique_ptr<Command> cmd);
  // All or nothing: on failure every applied command is reverted. One undo step.
  Result<void> transaction(std::vector<std::unique_ptr<Command>> cmds);
  Result<void> undo();
  Result<void> redo();
  const std::vector<std::string>& log() const { return log_; }

  static Result<void> replay(std::span<const std::string> log, const CommandRegistry& reg, CommandStack& into);

 private:
  using Group = std::vector<std::unique_ptr<Command>>;

  std::vector<Group> undo_;
  std::vector<Group> redo_;
  std::vector<std::string> log_;
};

}  // namespace chaos
