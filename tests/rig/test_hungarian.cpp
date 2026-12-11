#include "rig/hungarian.h"

#include <catch2/catch_test_macros.hpp>

using namespace chaos;

TEST_CASE("Hungarian finds the square optimum", "[hungarian]") {
  const std::vector<float> c{4, 1, 3, 2, 0, 5, 3, 2, 2};
  CHECK(hungarian(c, 3, 3) == std::vector<int>{1, 0, 2});
}

TEST_CASE("Hungarian handles more columns than rows", "[hungarian]") {
  const std::vector<float> c{9, 9, 1, 9, 9, 2, 9, 0};
  CHECK(hungarian(c, 2, 4) == std::vector<int>{2, 3});
}

TEST_CASE("Hungarian ties pick the lowest columns", "[hungarian]") {
  const std::vector<float> c(6, 0.0f);
  CHECK(hungarian(c, 2, 3) == std::vector<int>{0, 1});
}
