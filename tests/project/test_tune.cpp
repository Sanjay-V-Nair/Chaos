#include "project/tune.h"
#include "synthetic_project.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <vector>

using namespace chaos;

TEST_CASE("tune_cost weighs error, jitter, skate and flips") {
  SolveMetrics m{};
  m.jitter_p95_deg = 2;
  m.foot_skate_m = 0.01f;
  m.flips = 1;
  CHECK(tune_cost(1, m) == Catch::Approx(3.5f));
}

TEST_CASE("best_hold finds the lowest cost and keeps the user's value on a tie") {
  std::vector<float> tried;
  const auto near = [&](float best) {
    return [&tried, best](float v) -> Result<float> {
      tried.push_back(v);
      return std::fabs(v - best);
    };
  };
  CHECK(best_hold(kHoldGrid, 4, near(10)).value() == 10);
  CHECK(tried == std::vector<float>{4, 0, 2, 6, 8, 10, 14, 20});  // the user's value once, first
  CHECK(best_hold(kHoldGrid, 5, near(5)).value() == 5);
  CHECK(best_hold(kHoldGrid, 7, [](float) -> Result<float> { return 1.0f; }).value() == 7);
}

TEST_CASE("best_hold skips failures, but stops on cancel") {
  const auto fail = [](Errc code) { return std::unexpected(make_error(code, "x")); };
  CHECK(best_hold(kHoldGrid, 4, [&](float v) -> Result<float> {
          if (v < 14) return fail(Errc::invalid_argument);
          return v;
        }).value() == 14);
  const auto none = best_hold(kHoldGrid, 4, [&](float) -> Result<float> { return fail(Errc::no_subject); });
  REQUIRE_FALSE(none);
  CHECK(none.error().code == Errc::no_subject);
  int calls = 0;
  const auto stopped = best_hold(kHoldGrid, 4, [&](float) -> Result<float> {
    if (++calls == 2) return fail(Errc::cancelled);
    return 1.0f;
  });
  REQUIRE_FALSE(stopped);
  CHECK(stopped.error().code == Errc::cancelled);
  CHECK(calls == 2);
}

TEST_CASE("tune_hold picks a value whose solve beats the user's") {
  const auto cache = test::synthetic_cache(1, 3);
  SessionModel s;
  s.hold_deg = 20;  // freezes the walk
  std::atomic<float> fraction{0};
  const auto best = tune_hold(cache, s, {nullptr, &fraction});
  REQUIRE(best);
  CHECK(*best < 20);
  CHECK(fraction > 0.7f);  // 20 is on the grid: 8 values, the last starts at 7 of 9
  s.hold_deg = *best;
  CHECK(tune_hold(cache, s, {}).value() == *best);
  const std::atomic<bool> cancel{true};
  const auto stopped = tune_hold(cache, s, {&cancel});
  REQUIRE_FALSE(stopped);
  CHECK(stopped.error().code == Errc::cancelled);
}
