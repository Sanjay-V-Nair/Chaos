#include "fbx_text.h"
#include "rig/fbx_import.h"
#include "rig/rig_mesh.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

using namespace chaos;
using chaos::test::FbxMesh;
using chaos::test::FbxNode;

namespace {

bool near(Vec3 a, Vec3 b) { return length(a - b) < 1e-5f; }

// Hips at 1 m, Spine 0.1 m above; the triangle is skinned to Spine.
const std::vector<FbxNode> kNodes{{"Hips", -1, {0, 100, 0}}, {"Spine", 0, {0, 10, 0}}};

struct Loaded {
  Rig rig;
  RigMesh mesh;
};

Loaded load(std::span<const FbxMesh> meshes) {
  const auto bytes = test::fbx_bytes(kNodes, 1, 1, meshes);
  auto rig = import_fbx(bytes);
  REQUIRE(rig.has_value());
  auto mesh = import_fbx_mesh(bytes, *rig);
  REQUIRE(mesh.has_value());
  return {std::move(*rig), std::move(*mesh)};
}

}  // namespace

TEST_CASE("fbx mesh imports one skinned triangle", "[rig_mesh]") {
  const std::vector<FbxMesh> m{{1, "Skin", "C:\\tex\\body.png"}};
  const auto [rig, mesh] = load(m);
  REQUIRE(mesh.positions.size() == 3);
  CHECK(mesh.indices == std::vector<std::uint32_t>{0, 1, 2});
  REQUIRE(mesh.parts.size() == 1);
  CHECK(mesh.parts[0].first == 0);
  CHECK(mesh.parts[0].count == 3);
  REQUIRE(mesh.materials.size() == 1);
  CHECK(mesh.materials[0].name == "Skin");
  CHECK(mesh.materials[0].texture.ends_with("body.png"));
  CHECK(near(mesh.materials[0].color, {0.8f, 0.6f, 0.4f}));
  CHECK(near(mesh.positions[1], {0.1f, 0, 0}));
  CHECK(near(mesh.normals[0], {0, 0, 1}));
  CHECK(std::fabs(mesh.uvs[2][1] - 0.0f) < 1e-6f);  // V flipped: (0, 1) → (0, 0)
  CHECK(std::fabs(mesh.uvs[0][1] - 1.0f) < 1e-6f);
  for (std::size_t v = 0; v < 3; ++v) {
    CHECK(mesh.joints[v][0] == 1);
    CHECK(mesh.weights[v][0] == 1.0f);
  }
}

TEST_CASE("fbx without meshes imports an empty mesh", "[rig_mesh]") {
  const auto bytes = test::fbx_bytes(kNodes);
  auto rig = import_fbx(bytes);
  REQUIRE(rig.has_value());
  const auto mesh = import_fbx_mesh(bytes, *rig);
  REQUIRE(mesh.has_value());
  CHECK(mesh->positions.empty());
  CHECK(mesh->parts.empty());
}

TEST_CASE("skin_mesh at bind pose returns bind positions", "[rig_mesh]") {
  const std::vector<FbxMesh> m{{1}};
  const auto [rig, mesh] = load(m);
  const auto skinned = skin_mesh(mesh, rig, rig_world_bind(rig));
  REQUIRE(skinned.positions.size() == 3);
  for (std::size_t v = 0; v < 3; ++v) CHECK(near(skinned.positions[v], mesh.positions[v]));
}

TEST_CASE("skin_mesh follows a rotated bone", "[rig_mesh]") {
  const std::vector<FbxMesh> m{{1}};
  const auto [rig, mesh] = load(m);
  auto pose = rig_world_bind(rig);
  const float h = std::numbers::pi_v<float> / 4;  // 90° about Y
  pose[1].r = normalize(Quat{std::cos(h), 0, std::sin(h), 0} * pose[1].r);
  const auto skinned = skin_mesh(mesh, rig, pose);
  // Vertex (0.1, 0, 0) sits 1.1 m below-left of Spine's origin (0, 1.1, 0): offset (0.1, −1.1, 0) turns to (0, −1.1, −0.1).
  CHECK(near(skinned.positions[1], {0, 0, -0.1f}));
  CHECK(near(skinned.normals[0], {1, 0, 0}));
}

TEST_CASE("unweighted vertex stays at bind", "[rig_mesh]") {
  const std::vector<FbxMesh> m{{-1}};
  const auto [rig, mesh] = load(m);
  CHECK(mesh.weights[0] == std::array<float, 4>{0, 0, 0, 0});
  auto pose = rig_world_bind(rig);
  pose[0].t = pose[0].t + Vec3{5, 0, 0};
  const auto skinned = skin_mesh(mesh, rig, pose);
  CHECK(near(skinned.positions[1], mesh.positions[1]));
}

TEST_CASE("blended vertices sit where every weighted bone puts them when the file is saved off its bind pose", "[rig_mesh]") {
  std::vector<FbxMesh> m{{1}};
  m[0].bind_offset = {0, 0, 5};  // Spine stood 5 cm further +Z when the skin was bound; Hips did not move
  m[0].blend_bone = 0;
  const auto [rig, mesh] = load(m);
  CHECK(mesh.weights[1][0] == 0.5f);
  // Spine's half moves the vertex −5 cm in Z, Hips' half leaves it: −2.5 cm.
  CHECK(near(mesh.positions[1], {0.1f, 0, -0.025f}));
}

TEST_CASE("unskinned mesh under a rig bone follows that bone", "[rig_mesh]") {
  std::vector<FbxMesh> m{{-1}};
  m[0].parent = 1;
  const auto [rig, mesh] = load(m);
  CHECK(mesh.joints[0][0] == 1);
  auto pose = rig_world_bind(rig);
  pose[1].t = pose[1].t + Vec3{0.5f, 0, 0};
  const auto skinned = skin_mesh(mesh, rig, pose);
  CHECK(near(skinned.positions[1], mesh.positions[1] + Vec3{0.5f, 0, 0}));
}
