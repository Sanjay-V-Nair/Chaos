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

TEST_CASE("guarded turns a thrown exception into an error") {
  auto r = chaos::guarded([]() -> chaos::Result<int> { throw std::bad_alloc(); });
  REQUIRE_FALSE(r);
  CHECK(r.error().code == chaos::Errc::io);
  CHECK(chaos::guarded([]() -> chaos::Result<int> { return 7; }).value() == 7);
}
