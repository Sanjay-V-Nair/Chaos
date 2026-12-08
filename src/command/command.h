#pragma once

#include "core/error.h"

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <string_view>

namespace chaos {

// Every edit, from the UI or the Director, is a Command.
class Command {
 public:
  virtual ~Command() = default;
  virtual std::string_view name() const = 0;  // no tab or newline
  virtual std::string params() const = 0;     // one line, no newline
  virtual Result<void> apply() = 0;
  virtual void revert() = 0;  // only called after a successful apply
};

using CommandFactory = std::function<Result<std::unique_ptr<Command>>(std::string_view params)>;

// Rebuilds commands from their logged name and params.
class CommandRegistry {
 public:
  void add(std::string name, CommandFactory factory);
  Result<std::unique_ptr<Command>> make(std::string_view name, std::string_view params) const;

 private:
  std::map<std::string, CommandFactory, std::less<>> factories_;
};

}  // namespace chaos
