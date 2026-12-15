#include "rig/rig_mesh.h"

#include "core/file_io.h"

#include <ufbx.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <unordered_map>

namespace chaos {
namespace {

constexpr std::size_t kMaxCorners = 2'000'000;

std::unexpected<Error> bad(std::string message) {
  return std::unexpected(make_error(Errc::invalid_argument, "FBX mesh: " + std::move(message)));
}

Vec3 vec(ufbx_vec3 v) { return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

Vec3 unit_or(Vec3 v, Vec3 fallback) {
  const float n = length(v);
  return n > 1e-12f ? v * (1.0f / n) : fallback;
}

// Rig bone for a ufbx node: its own name, else the nearest ancestor's; −1 when none is in the rig.
std::int16_t rig_bone(const ufbx_node* n, const std::unordered_map<std::string, std::int16_t>& by_name) {
  for (; n; n = n->parent)
    if (const auto it = by_name.find(std::string(n->name.data, n->name.length)); it != by_name.end()) return it->second;
  return -1;
}

RigMaterial material_of(const ufbx_material* m) {
  RigMaterial out{std::string(m->name.data, m->name.length), {1, 1, 1}, {}};
  const ufbx_material_map& base = m->pbr.base_color;
  if (base.has_value) out.color = {static_cast<float>(base.value_vec4.x), static_cast<float>(base.value_vec4.y),
                                   static_cast<float>(base.value_vec4.z)};
  const ufbx_texture* t = base.texture ? base.texture : m->fbx.diffuse_color.texture;
  if (t) out.texture = std::string(t->filename.data, t->filename.length);
  return out;
}

// Up to four strongest weights of one skinned vertex, renormalized; all zero when none maps to the rig.
void vertex_weights(const ufbx_skin_deformer& skin, std::uint32_t vertex, std::span<const std::int16_t> cluster_bone,
                    std::array<std::int16_t, 4>& joints, std::array<float, 4>& weights) {
  joints.fill(-1);
  weights.fill(0);
  const ufbx_skin_vertex& sv = skin.vertices.data[vertex];
  std::vector<std::pair<float, std::int16_t>> w;
  for (std::uint32_t i = 0; i < sv.num_weights; ++i) {
    const ufbx_skin_weight& sw = skin.weights.data[sv.weight_begin + i];
    const std::int16_t b = cluster_bone[sw.cluster_index];
    if (b >= 0 && sw.weight > 0) w.emplace_back(static_cast<float>(sw.weight), b);
  }
  std::stable_sort(w.begin(), w.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  if (w.size() > 4) w.resize(4);
  float sum = 0;
  for (const auto& [x, b] : w) sum += x;
  for (std::size_t i = 0; i < w.size(); ++i) {
    joints[i] = w[i].second;
    weights[i] = w[i].first / sum;
  }
}

// World position and normal of one corner in the pose the file is saved in, which is the rig's bind (the bones'
// world transforms): skinned to every weighted cluster's current bone, else through the mesh node.
void corner_bind(const ufbx_mesh& mesh, const ufbx_node& node, std::size_t corner, Vec3& p, Vec3& n) {
  const ufbx_vec3 lp = ufbx_get_vertex_vec3(&mesh.vertex_position, corner);
  const ufbx_vec3 ln = mesh.vertex_normal.exists ? ufbx_get_vertex_vec3(&mesh.vertex_normal, corner) : ufbx_vec3{0, 0, 0};
  const auto place = [&](const ufbx_matrix& m, float w) {
    const ufbx_matrix nm = ufbx_matrix_for_normals(&m);
    p = p + vec(ufbx_transform_position(&m, lp)) * w;
    n = n + vec(ufbx_transform_direction(&nm, ln)) * w;
  };
  p = n = Vec3{};
  float total = 0;
  if (mesh.skin_deformers.count > 0) {
    const ufbx_skin_deformer& skin = *mesh.skin_deformers.data[0];
    const ufbx_skin_vertex& sv = skin.vertices.data[mesh.vertex_indices.data[corner]];
    for (std::uint32_t i = 0; i < sv.num_weights; ++i) {
      const ufbx_skin_weight& sw = skin.weights.data[sv.weight_begin + i];
      if (sw.weight <= 0) continue;
      place(skin.clusters.data[sw.cluster_index]->geometry_to_world, static_cast<float>(sw.weight));
      total += static_cast<float>(sw.weight);
    }
  }
  if (total > 0) {
    p = p * (1.0f / total);
    return;
  }
  p = n = Vec3{};
  place(node.geometry_to_world, 1);
}

}  // namespace

Result<RigMesh> import_fbx_mesh(std::span<const std::byte> bytes, const Rig& rig) {
  ufbx_load_opts opts{};
  opts.target_axes = ufbx_axes_right_handed_y_up;
  opts.target_unit_meters = 1.0;
  opts.space_conversion = UFBX_SPACE_CONVERSION_MODIFY_GEOMETRY;
  ufbx_error error{};
  const std::unique_ptr<ufbx_scene, decltype(&ufbx_free_scene)> scene(ufbx_load_memory(bytes.data(), bytes.size(), &opts, &error),
                                                                     &ufbx_free_scene);
  if (!scene) return bad(std::string(error.description.data, error.description.length));

  std::unordered_map<std::string, std::int16_t> by_name;
  for (std::size_t b = 0; b < rig.names.size(); ++b) by_name.emplace(rig.names[b], static_cast<std::int16_t>(b));

  RigMesh out;
  std::unordered_map<const ufbx_material*, std::uint32_t> material_index;
  const auto material_of_face = [&](const ufbx_mesh& mesh, std::size_t face) -> std::uint32_t {
    const ufbx_material* m = nullptr;
    if (mesh.face_material.count > face && mesh.face_material.data[face] < mesh.materials.count)
      m = mesh.materials.data[mesh.face_material.data[face]];
    if (const auto it = material_index.find(m); it != material_index.end()) return it->second;
    const auto i = static_cast<std::uint32_t>(out.materials.size());
    out.materials.push_back(m ? material_of(m) : RigMaterial{"(default)", {0.7f, 0.7f, 0.7f}, {}});
    material_index.emplace(m, i);
    return i;
  };

  std::size_t corners = 0;
  for (std::size_t i = 0; i < scene->meshes.count; ++i) corners += scene->meshes.data[i]->num_triangles * 3 *
                                                                   std::max<std::size_t>(1, scene->meshes.data[i]->instances.count);
  if (corners > kMaxCorners) return bad("more than 2,000,000 triangle corners");

  std::vector<std::uint32_t> tri;
  for (std::size_t i = 0; i < scene->meshes.count; ++i) {
    const ufbx_mesh& mesh = *scene->meshes.data[i];
    const ufbx_skin_deformer* skin = mesh.skin_deformers.count > 0 ? mesh.skin_deformers.data[0] : nullptr;
    std::vector<std::int16_t> cluster_bone;
    if (skin)
      for (std::size_t c = 0; c < skin->clusters.count; ++c) cluster_bone.push_back(rig_bone(skin->clusters.data[c]->bone_node, by_name));
    tri.resize(mesh.max_face_triangles * 3);
    for (std::size_t inst = 0; inst < mesh.instances.count; ++inst) {
      const ufbx_node& node = *mesh.instances.data[inst];
      const std::int16_t rigid_bone = skin ? std::int16_t{-1} : rig_bone(&node, by_name);
      // One part per material, in material order of first use.
      std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> by_material;
      std::vector<std::uint32_t> order;
      for (std::size_t f = 0; f < mesh.faces.count; ++f) {
        const std::uint32_t mat = material_of_face(mesh, f);
        auto [it, fresh] = by_material.try_emplace(mat);
        if (fresh) order.push_back(mat);
        const std::uint32_t n = ufbx_triangulate_face(tri.data(), tri.size(), &mesh, mesh.faces.data[f]);
        it->second.insert(it->second.end(), tri.begin(), tri.begin() + n * 3);
      }
      for (const std::uint32_t mat : order) {
        const auto& cs = by_material[mat];
        out.parts.push_back({static_cast<std::uint32_t>(out.indices.size()), static_cast<std::uint32_t>(cs.size()), mat});
        for (std::size_t k = 0; k < cs.size(); k += 3) {
          Vec3 p[3], n[3];
          for (int j = 0; j < 3; ++j) corner_bind(mesh, node, cs[k + static_cast<std::size_t>(j)], p[j], n[j]);
          const Vec3 face_n = unit_or(cross(p[1] - p[0], p[2] - p[0]), {0, 1, 0});
          for (int j = 0; j < 3; ++j) {
            const std::uint32_t c = cs[k + static_cast<std::size_t>(j)];
            out.indices.push_back(static_cast<std::uint32_t>(out.positions.size()));
            out.positions.push_back(p[j]);
            out.normals.push_back(unit_or(n[j], face_n));
            std::array<float, 2> uv{0, 0};
            if (mesh.vertex_uv.exists) {
              const ufbx_vec2 t = ufbx_get_vertex_vec2(&mesh.vertex_uv, c);
              uv = {static_cast<float>(t.x), 1.0f - static_cast<float>(t.y)};
            }
            out.uvs.push_back(uv);
            std::array<std::int16_t, 4> jt{-1, -1, -1, -1};
            std::array<float, 4> wt{0, 0, 0, 0};
            if (skin) vertex_weights(*skin, mesh.vertex_indices.data[c], cluster_bone, jt, wt);
            else if (rigid_bone >= 0) jt[0] = rigid_bone, wt[0] = 1;  // a prop under a bone moves with it
            out.joints.push_back(jt);
            out.weights.push_back(wt);
          }
        }
      }
    }
  }
  return out;
}

Result<RigMesh> load_fbx_mesh(const std::filesystem::path& path, const Rig& rig) {
  auto bytes = read_file(path);
  if (!bytes) return std::unexpected(bytes.error());
  return import_fbx_mesh(*bytes, rig);
}

SkinnedVertices skin_mesh(const RigMesh& mesh, const Rig& rig, std::span<const Xform> pose) {
  const std::vector<Xform> bind = rig_world_bind(rig);
  // Skin transform per bone: pose · bind⁻¹.
  std::vector<Xform> skin(bind.size());
  for (std::size_t b = 0; b < bind.size() && b < pose.size(); ++b) {
    const Quat r = normalize(pose[b].r * conjugate(bind[b].r));
    skin[b] = {r, pose[b].t - rotate(r, bind[b].t)};
  }
  SkinnedVertices out{mesh.positions, mesh.normals};
  for (std::size_t v = 0; v < mesh.positions.size(); ++v) {
    Vec3 p{}, n{};
    float total = 0;
    for (std::size_t k = 0; k < 4; ++k) {
      const std::int16_t b = mesh.joints[v][k];
      const float w = mesh.weights[v][k];
      if (b < 0 || w <= 0 || static_cast<std::size_t>(b) >= skin.size()) continue;
      const Xform& s = skin[static_cast<std::size_t>(b)];
      p = p + (rotate(s.r, mesh.positions[v]) + s.t) * w;
      n = n + rotate(s.r, mesh.normals[v]) * w;
      total += w;
    }
    if (total <= 0) continue;  // not skinned: stays at bind
    out.positions[v] = p * (1.0f / total);
    out.normals[v] = unit_or(n, mesh.normals[v]);
  }
  return out;
}

}  // namespace chaos
