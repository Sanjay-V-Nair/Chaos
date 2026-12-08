#include "core/error.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Result carries value or error") {
  chaos::Result<int> ok = 7;
  chaos::Result<int> bad = std::unexpected(chaos::make_error(chaos::Errc::truncated, "cut at 40"));
  REQUIRE(ok.value() == 7);
  REQUIRE_FALSE(bad.has_value());
  REQUIRE(bad.error().code == chaos::Errc::truncated);
  REQUIRE(chaos::to_string(chaos::Errc::truncated) == "truncated");
}
