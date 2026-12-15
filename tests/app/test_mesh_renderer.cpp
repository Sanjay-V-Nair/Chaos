#include "app/mesh_renderer.h"
#include "app/vk_context.h"

#include <catch2/catch_test_macros.hpp>

using namespace chaos;

namespace {

RigMesh triangle(std::uint32_t materials) {
  RigMesh m;
  m.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  m.normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
  m.uvs = {{0, 0}, {1, 0}, {0, 1}};
  m.joints.assign(3, {-1, -1, -1, -1});
  m.weights.assign(3, {0, 0, 0, 0});
  m.indices = {0, 1, 2};
  for (std::uint32_t i = 0; i < materials; ++i) m.materials.push_back({"m" + std::to_string(i), {1, 1, 1}, {}});
  m.parts.push_back({0, 3, 0});
  return m;
}

}  // namespace

TEST_CASE("mesh renderer uploads a textured mesh on a headless device", "[mesh_renderer]") {
  auto vk = VkContext::create(nullptr);
  REQUIRE(vk.has_value());
  CHECK((*vk)->depth_format() == VK_FORMAT_D32_SFLOAT);
  auto r = MeshRenderer::create(**vk, VK_FORMAT_B8G8R8A8_UNORM, VK_FORMAT_D32_SFLOAT);
  INFO((r ? std::string() : r.error().message));
  REQUIRE(r.has_value());

  const RigMesh mesh = triangle(2);
  std::vector<std::shared_ptr<const RgbaImage>> textures(2);
  textures[0] = std::make_shared<const RgbaImage>(RgbaImage{2, 1, {255, 0, 0, 255, 0, 255, 0, 255}});  // material 1 has none: white
  const std::vector<Vec3> colors{{1, 1, 1}, {0.5f, 0.5f, 0.5f}};
  auto up = (*r)->upload(mesh, textures, colors);
  INFO((up ? std::string() : up.error().message));
  REQUIRE(up.has_value());

  REQUIRE((*r)->upload(RigMesh{}, {}, {}).has_value());  // no mesh: draws nothing
  CHECK_FALSE((*r)->upload(mesh, {}, colors).has_value());  // one texture slot per material
}
