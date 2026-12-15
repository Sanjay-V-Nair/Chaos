#pragma once

// The rig's meshes for the viewport preview (spec §9.1, phase 4b design): skinned on the CPU, never part of the
// clip or the .chaos file. Same space as import_fbx: metres, right-handed, Y up.

#include "codec/error_metric.h"
#include "core/error.h"
#include "rig/rig.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

namespace chaos {

struct RigMaterial {
  std::string name;
  Vec3 color;           // base colour, 0..1
  std::string texture;  // base-colour texture file name as stored in the FBX ("" = none)
};

struct MeshPart {
  std::uint32_t first, count;  // index range
  std::uint32_t material;      // into RigMesh::materials
};

// One vertex per triangle corner.
struct RigMesh {
  std::vector<Vec3> positions;  // world bind
  std::vector<Vec3> normals;
  std::vector<std::array<float, 2>> uvs;            // V flipped for Vulkan
  std::vector<std::array<std::int16_t, 4>> joints;  // rig bones, −1 unused
  std::vector<std::array<float, 4>> weights;        // sum 1, or all 0 = not skinned (stays at bind)
  std::vector<std::uint32_t> indices;
  std::vector<MeshPart> parts;
  std::vector<RigMaterial> materials;
};

// Every mesh in the file. A skin cluster's bone maps to the rig by name, walking up to the nearest rig bone;
// weights on bones with no match are dropped. An unskinned mesh under a rig bone follows that bone. More than 2,000,000 corners is invalid_argument.
Result<RigMesh> import_fbx_mesh(std::span<const std::byte> bytes, const Rig& rig);
Result<RigMesh> load_fbx_mesh(const std::filesystem::path& path, const Rig& rig);

struct SkinnedVertices {
  std::vector<Vec3> positions;
  std::vector<Vec3> normals;
};

// Linear blend skinning. pose: world transform of every rig bone.
SkinnedVertices skin_mesh(const RigMesh& mesh, const Rig& rig, std::span<const Xform> pose);

}  // namespace chaos
