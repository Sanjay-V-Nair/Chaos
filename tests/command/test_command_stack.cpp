#include "command/command_stack.h"

#include <catch2/catch_test_macros.hpp>

#include <charconv>
#include <memory>
#include <string>
#include <vector>

namespace {
using chaos::Errc;

class AddCommand : public chaos::Command {
 public:
  AddCommand(int& target, int n, std::string params = {}) : target_(target), n_(n), params_(std::move(params)) {
    if (params_.empty()) params_ = std::to_string(n);
  }
  std::string_view name() const override { return "add"; }
  std::string params() const override { return params_; }
  chaos::Result<void> apply() override {
    target_ += n_;
    return {};
  }
  void revert() override { target_ -= n_; }

 private:
  int& target_;
  int n_;
  std::string params_;
};

class FailCommand : public chaos::Command {
 public:
  std::string_view name() const override { return "fail"; }
  std::string params() const override { return ""; }
  chaos::Result<void> apply() override {
    return std::unexpected(chaos::make_error(Errc::command_failed, "always fails"));
  }
  void revert() override {}
};

std::unique_ptr<chaos::Command> add(int& v, int n) { return std::make_unique<AddCommand>(v, n); }

template <class... Ts>
std::vector<std::unique_ptr<chaos::Command>> group(Ts&&... cmds) {
  std::vector<std::unique_ptr<chaos::Command>> out;
  (out.push_back(std::forward<Ts>(cmds)), ...);
  return out;
}

chaos::CommandRegistry registry_for(int& v) {
  chaos::CommandRegistry reg;
  reg.add("add", [&v](std::string_view params) -> chaos::Result<std::unique_ptr<chaos::Command>> {
    int n = 0;
    auto [p, ec] = std::from_chars(params.data(), params.data() + params.size(), n);
    if (ec != std::errc{} || p != params.data() + params.size())
      return std::unexpected(chaos::make_error(Errc::invalid_argument, "bad add params"));
    return std::make_unique<AddCommand>(v, n);
  });
  return reg;
}
}  // namespace

TEST_CASE("execute, undo, redo") {
  int v = 0;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(add(v, 5)).has_value());
  REQUIRE(v == 5);
  REQUIRE(stack.undo().has_value());
  REQUIRE(v == 0);
  REQUIRE(stack.redo().has_value());
  REQUIRE(v == 5);
}

TEST_CASE("undo on empty stack is nothing_to_undo") {
  chaos::CommandStack stack;
  REQUIRE(stack.undo().error().code == Errc::nothing_to_undo);
  REQUIRE(stack.redo().error().code == Errc::nothing_to_redo);
  REQUIRE(stack.log().empty());
}

TEST_CASE("redo cleared by new execute") {
  int v = 0;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(add(v, 5)).has_value());
  REQUIRE(stack.undo().has_value());
  REQUIRE(stack.execute(add(v, 2)).has_value());
  REQUIRE(stack.redo().error().code == Errc::nothing_to_redo);
  REQUIRE(v == 2);
}

TEST_CASE("failed command is not logged and changes nothing") {
  int v = 0;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(std::make_unique<FailCommand>()).error().code == Errc::command_failed);
  REQUIRE(stack.log().empty());
  REQUIRE(stack.undo().error().code == Errc::nothing_to_undo);
}

TEST_CASE("transaction rolls back when 3rd command fails") {
  int v = 0;
  chaos::CommandStack stack;
  auto r = stack.transaction(group(add(v, 1), add(v, 2), std::make_unique<FailCommand>()));
  REQUIRE(r.error().code == Errc::command_failed);
  REQUIRE(v == 0);
  REQUIRE(stack.log().empty());
  REQUIRE(stack.undo().error().code == Errc::nothing_to_undo);
}

TEST_CASE("successful transaction is one undo step") {
  int v = 0;
  chaos::CommandStack stack;
  REQUIRE(stack.transaction(group(add(v, 1), add(v, 2), add(v, 3))).has_value());
  REQUIRE(v == 6);
  REQUIRE(stack.undo().has_value());
  REQUIRE(v == 0);
  REQUIRE(stack.undo().error().code == Errc::nothing_to_undo);
}

TEST_CASE("params containing newline are invalid_argument") {
  int v = 0;
  chaos::CommandStack stack;
  auto r = stack.execute(std::make_unique<AddCommand>(v, 1, "1\nexec\tadd\t99"));
  REQUIRE(r.error().code == Errc::invalid_argument);
  REQUIRE(v == 0);
  REQUIRE(stack.log().empty());
  auto t = stack.transaction(group(add(v, 1), std::make_unique<AddCommand>(v, 1, "a\nb")));
  REQUIRE(t.error().code == Errc::invalid_argument);
  REQUIRE(v == 0);
}

TEST_CASE("replay of log reproduces final state") {
  int v = 0;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(add(v, 5)).has_value());
  REQUIRE(stack.transaction(group(add(v, 1), add(v, 2))).has_value());
  REQUIRE(stack.undo().has_value());
  REQUIRE(stack.execute(add(v, 10)).has_value());
  REQUIRE(stack.undo().has_value());
  REQUIRE(stack.redo().has_value());
  REQUIRE(v == 15);

  int w = 0;
  auto reg = registry_for(w);
  chaos::CommandStack fresh;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, fresh).has_value());
  REQUIRE(w == 15);
  REQUIRE(fresh.log() == stack.log());
}

TEST_CASE("replay with unknown command name is unknown_command") {
  int w = 0;
  auto reg = registry_for(w);
  chaos::CommandStack fresh;
  std::vector<std::string> log{"exec\tadd\t1", "exec\tscale\t2"};
  REQUIRE(chaos::CommandStack::replay(log, reg, fresh).error().code == Errc::unknown_command);
}

TEST_CASE("replay of malformed line is invalid_argument") {
  int w = 0;
  auto reg = registry_for(w);
  chaos::CommandStack fresh;
  std::vector<std::string> log{"begin", "exec\tadd\t1"};  // missing end
  REQUIRE(chaos::CommandStack::replay(log, reg, fresh).error().code == Errc::invalid_argument);
  std::vector<std::string> junk{"jump\tadd"};
  REQUIRE(chaos::CommandStack::replay(junk, reg, fresh).error().code == Errc::invalid_argument);
}
