#include "project/session.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("session commands undo and replay") {
  chaos::SessionModel m;
  chaos::CommandStack stack;
  REQUIRE(stack.execute(chaos::make_set_subject_height(m, 1.82f)).has_value());
  REQUIRE(m.subject_height_m == 1.82f);
  REQUIRE(stack.undo().has_value());
  REQUIRE(m.subject_height_m == 1.75f);
  REQUIRE(stack.execute(chaos::make_select_subject(m, {3, 1})).has_value());
  REQUIRE(stack.log().back() == "exec\tselect_subject\t3 1");
  REQUIRE(m.subject->frame == 3);
  REQUIRE(stack.undo().has_value());
  REQUIRE_FALSE(m.subject.has_value());
  REQUIRE(stack.redo().has_value());

  chaos::SessionModel fresh;
  auto reg = chaos::make_session_registry(fresh);
  chaos::CommandStack replayed;
  REQUIRE(chaos::CommandStack::replay(stack.log(), reg, replayed).has_value());
  REQUIRE(fresh.subject_height_m == 1.75f);
  REQUIRE(fresh.subject->frame == 3);
  REQUIRE(fresh.subject->index == 1);
}

TEST_CASE("bad session params are invalid_argument") {
  chaos::SessionModel m;
  auto reg = chaos::make_session_registry(m);
  REQUIRE(reg.make("set_subject_height", "abc").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_subject_height", "1.82x").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_subject_height", "3.5").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("select_subject", "3").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("select_subject", "3 -1").error().code == chaos::Errc::invalid_argument);
  REQUIRE(reg.make("set_subject_height", "1.9").has_value());
}
