#include "asf_amc.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace chaos;

namespace {
constexpr const char* kAsf = R"(:version 1.10
:units
  mass 1.0
  length 1.0
  angle deg
:root
   order TX TY TZ RX RY RZ
   axis XYZ
   position 0 0 0
   orientation 0 0 0
:bonedata
  begin
     id 1
     name a
     direction 0 1 0
     length 10
     axis 0 0 0 XYZ
    dof rx ry rz
    limits (-180 180)
     (-180 180)
     (-180 180)
  end
  begin
     id 2
     name b
     direction 1 0 0
     length 5
     axis 0 0 90 XYZ
    dof rx
    limits (-180 180)
  end
:hierarchy
  begin
    root a
    a b
  end
)";

constexpr const char* kAmc = R"(#comment
:FULLY-SPECIFIED
:DEGREES
1
root 1 2 3 0 0 0
a 90 0 0
b 30
2
root 0 0 0 0 0 0
a 0 0 0
b 0
)";

Quat deg(Vec3 axis, float d) { return axis_angle(axis, d * 3.14159265f / 180); }
}  // namespace

TEST_CASE("ASF/AMC loads bones, offsets and rotations", "[asf]") {
  const auto c = parse_asf_amc(kAsf, kAmc, 0.1f, 120);
  REQUIRE(c.has_value());
  CHECK(c->bone_names == std::vector<std::string>{"root", "a", "b"});
  CHECK(c->parents == std::vector<std::int16_t>{-1, 0, 1});
  CHECK(std::fabs(c->offsets[2].y - 1.0f) < 1e-6f);  // b starts at a's end: 10 × 0.1 along +y
  REQUIRE(c->frames() == 2);
  CHECK(c->rate_hz == 120);
  CHECK(std::fabs(c->root[0].x - 0.1f) < 1e-6f);
  CHECK(std::fabs(c->root[0].z - 0.3f) < 1e-6f);
  CHECK(angle_between(c->rotations[1], deg({1, 0, 0}, 90)) < 1e-5f);
  // b's axis turns its x by 90° about z, so its rx rotates about world +y.
  CHECK(angle_between(c->rotations[2], deg({0, 1, 0}, 30)) < 1e-5f);
  CHECK(angle_between(c->rotations[3 + 1], Quat{}) < 1e-6f);
}

TEST_CASE("AMC with an unknown bone is rejected", "[asf]") {
  CHECK_FALSE(parse_asf_amc(kAsf, "1\nroot 0 0 0 0 0 0\nzzz 1\n", 0.1f, 120).has_value());
}
