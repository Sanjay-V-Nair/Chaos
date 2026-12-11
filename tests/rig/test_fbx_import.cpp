#include "fbx_text.h"
#include "rig/fbx_import.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace chaos;
using chaos::test::FbxNode;

namespace {
bool near(Vec3 a, Vec3 b) { return length(a - b) < 1e-5f; }
}  // namespace

TEST_CASE("a three-bone FBX imports names, parents and offsets", "[fbx]") {
  const std::vector<FbxNode> n{{"Hips", -1, {0, 100, 0}}, {"Spine", 0, {0, 10, 0}}, {"Head", 1, {0, 10, 0}}};
  const auto rig = import_fbx(test::fbx_bytes(n));
  REQUIRE(rig.has_value());
  CHECK(rig->names == std::vector<std::string>{"Hips", "Spine", "Head"});
  CHECK(rig->parents == std::vector<std::int16_t>{-1, 0, 1});
  CHECK(near(rig->bind_t[0], {0, 1, 0}));
  CHECK(near(rig->bind_t[2], {0, 0.1f, 0}));
}

TEST_CASE("Z-up centimetre FBX comes out Y-up metres", "[fbx]") {
  const std::vector<FbxNode> n{{"Hips", -1, {0, 0, 100}}, {"Spine", 0, {0, 0, 50}}};
  const auto rig = import_fbx(test::fbx_bytes(n, 2));
  REQUIRE(rig.has_value());
  const auto world = rig_world_bind(*rig);
  CHECK(near(world[1].t - world[0].t, {0, 0.5f, 0}));
}

TEST_CASE("an FBX with no bones is rejected", "[fbx]") {
  const std::vector<FbxNode> n{{"Armature", -1, {}, {1, 1, 1}, false}};
  const auto rig = import_fbx(test::fbx_bytes(n));
  REQUIRE_FALSE(rig.has_value());
  CHECK(rig.error().message.find("no skeleton") != std::string::npos);
}

TEST_CASE("non-uniform scale is rejected", "[fbx]") {
  const std::vector<FbxNode> n{{"Hips", -1, {0, 100, 0}, {1, 2, 1}}, {"Spine", 0, {0, 10, 0}}};
  const auto rig = import_fbx(test::fbx_bytes(n));
  REQUIRE_FALSE(rig.has_value());
  CHECK(rig.error().message.find("non-uniform scale") != std::string::npos);
}

TEST_CASE("a null node above Hips is not a bone", "[fbx]") {
  const std::vector<FbxNode> n{{"Armature", -1, {0, 0, 0}, {1, 1, 1}, false}, {"Hips", 0, {0, 100, 0}}, {"Spine", 1, {0, 10, 0}}};
  const auto rig = import_fbx(test::fbx_bytes(n));
  REQUIRE(rig.has_value());
  CHECK(rig->names == std::vector<std::string>{"Hips", "Spine"});
  CHECK(rig->parents[0] == -1);
}

TEST_CASE("a rotated, uniformly scaled parent keeps world positions", "[fbx]") {
  const std::vector<FbxNode> n{{"Armature", -1, {}, {2, 2, 2}, false, {0, 90, 0}}, {"Hips", 0, {0, 50, 0}}, {"Hand", 1, {10, 0, 0}}};
  const auto rig = import_fbx(test::fbx_bytes(n));
  REQUIRE(rig.has_value());
  const auto world = rig_world_bind(*rig);
  CHECK(near(world[0].t, {0, 1, 0}));
  CHECK(near(world[1].t - world[0].t, {0, 0, -0.2f}));  // +X turned 90° about Y → −Z, doubled
}

TEST_CASE("the largest bone tree comes first", "[fbx]") {
  const std::vector<test::FbxNode> nodes{{"Prop", -1, {50, 0, 0}}, {"Hips", -1, {0, 100, 0}}, {"Spine", 1, {0, 10, 0}},
                                         {"Head", 2, {0, 10, 0}}};
  const std::string text = test::fbx_text(nodes);
  const auto rig = import_fbx(std::span(reinterpret_cast<const std::byte*>(text.data()), text.size()));
  REQUIRE(rig.has_value());
  CHECK(rig->names[0] == "Hips");
  CHECK(rig->parents[0] == -1);
}
