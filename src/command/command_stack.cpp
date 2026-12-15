#include "command/command_stack.h"

#include "core/log.h"

namespace chaos {
namespace {

std::unexpected<Error> fail(Errc code, std::string message) {
  return std::unexpected(make_error(code, std::move(message)));
}

Result<void> check_loggable(const Command& cmd) {
  const std::string_view name = cmd.name();
  if (name.empty() || name.find_first_of("\t\n") != std::string_view::npos)
    return fail(Errc::invalid_argument, "command name must be non-empty with no tab or newline");
  if (cmd.params().find('\n') != std::string::npos)
    return fail(Errc::invalid_argument, "params of '" + std::string(name) + "' contain a newline");
  return {};
}

std::string exec_line(const Command& cmd) { return "exec\t" + std::string(cmd.name()) + "\t" + cmd.params(); }

// Applies cmds in order; on failure reverts the ones already applied, newest first.
Result<void> apply_all(std::vector<std::unique_ptr<Command>>& cmds) {
  for (size_t i = 0; i < cmds.size(); ++i) {
    if (auto r = cmds[i]->apply(); !r) {
      while (i-- > 0) cmds[i]->revert();
      return r;
    }
  }
  return {};
}

void revert_all(std::vector<std::unique_ptr<Command>>& cmds) {
  for (auto it = cmds.rbegin(); it != cmds.rend(); ++it) (*it)->revert();
}

// Splits "exec\t<name>\t<params>" into name and params.
Result<std::pair<std::string_view, std::string_view>> parse_exec(std::string_view line) {
  const size_t a = line.find('\t');
  const size_t b = a == std::string_view::npos ? a : line.find('\t', a + 1);
  if (b == std::string_view::npos) return fail(Errc::invalid_argument, "malformed log line: " + std::string(line));
  return std::pair{line.substr(a + 1, b - a - 1), line.substr(b + 1)};
}

}  // namespace

void CommandRegistry::add(std::string name, CommandFactory factory) { factories_[std::move(name)] = std::move(factory); }

Result<std::unique_ptr<Command>> CommandRegistry::make(std::string_view name, std::string_view params) const {
  auto it = factories_.find(name);
  if (it == factories_.end()) return fail(Errc::unknown_command, "unknown command '" + std::string(name) + "'");
  return it->second(params);
}

Result<void> CommandStack::execute(std::unique_ptr<Command> cmd) {
  if (!cmd) return fail(Errc::invalid_argument, "null command");
  if (auto r = check_loggable(*cmd); !r) return r;
  if (auto r = cmd->apply(); !r) {
    chaos::log(LogLevel::warn, "command refused: " + exec_line(*cmd) + ": " + r.error().message);
    return r;
  }
  log_.push_back(exec_line(*cmd));
  chaos::log(LogLevel::debug, "command " + log_.back());
  Group g;
  g.push_back(std::move(cmd));
  undo_.push_back(std::move(g));
  redo_.clear();
  return {};
}

Result<void> CommandStack::transaction(std::vector<std::unique_ptr<Command>> cmds) {
  if (cmds.empty()) return {};
  for (const auto& c : cmds) {
    if (!c) return fail(Errc::invalid_argument, "null command in transaction");
    if (auto r = check_loggable(*c); !r) return r;
  }
  if (auto r = apply_all(cmds); !r) return r;
  log_.push_back("begin");
  for (const auto& c : cmds) {
    log_.push_back(exec_line(*c));
    chaos::log(LogLevel::debug, "command (transaction) " + log_.back());
  }
  log_.push_back("end");
  undo_.push_back(std::move(cmds));
  redo_.clear();
  return {};
}

Result<void> CommandStack::undo() {
  if (undo_.empty()) return fail(Errc::nothing_to_undo, "nothing to undo");
  revert_all(undo_.back());
  redo_.push_back(std::move(undo_.back()));
  undo_.pop_back();
  log_.push_back("undo");
  chaos::log(LogLevel::debug, "command undo");
  return {};
}

Result<void> CommandStack::redo() {
  if (redo_.empty()) return fail(Errc::nothing_to_redo, "nothing to redo");
  if (auto r = apply_all(redo_.back()); !r) return r;  // group stays on the redo stack
  undo_.push_back(std::move(redo_.back()));
  redo_.pop_back();
  log_.push_back("redo");
  chaos::log(LogLevel::debug, "command redo");
  return {};
}

Result<void> CommandStack::replay(std::span<const std::string> log, const CommandRegistry& reg, CommandStack& into) {
  bool in_txn = false;
  std::vector<std::unique_ptr<Command>> txn;
  for (const std::string& line : log) {
    Result<void> r;
    if (line == "begin" && !in_txn) {
      in_txn = true;
    } else if (line == "end" && in_txn) {
      in_txn = false;
      r = into.transaction(std::move(txn));
      txn.clear();
    } else if (line.starts_with("exec\t")) {
      auto parts = parse_exec(line);
      if (!parts) return std::unexpected(parts.error());
      auto cmd = reg.make(parts->first, parts->second);
      if (!cmd) return std::unexpected(cmd.error());
      if (in_txn)
        txn.push_back(std::move(*cmd));
      else
        r = into.execute(std::move(*cmd));
    } else if (line == "undo" && !in_txn) {
      r = into.undo();
    } else if (line == "redo" && !in_txn) {
      r = into.redo();
    } else {
      return fail(Errc::invalid_argument, "unexpected log line: " + line);
    }
    if (!r) return r;
  }
  if (in_txn) return fail(Errc::invalid_argument, "log ends inside a transaction");
  return {};
}

}  // namespace chaos
