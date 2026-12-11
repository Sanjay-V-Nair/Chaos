#include "rig/fbx_import.h"

#include "core/file_io.h"

#include <ufbx.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <unordered_map>

namespace chaos {
namespace {

constexpr std::size_t kMaxRigBones = 1024;
constexpr double kScaleTolerance = 1e-3;

std::unexpected<Error> bad(std::string message) { return std::unexpected(make_error(Errc::invalid_argument, "FBX: " + std::move(message))); }

}  // namespace

Result<Rig> import_fbx(std::span<const std::byte> bytes) {
  ufbx_load_opts opts{};
  opts.target_axes = ufbx_axes_right_handed_y_up;
  opts.target_unit_meters = 1.0;
  opts.space_conversion = UFBX_SPACE_CONVERSION_MODIFY_GEOMETRY;
  ufbx_error error{};
  const std::unique_ptr<ufbx_scene, decltype(&ufbx_free_scene)> scene(ufbx_load_memory(bytes.data(), bytes.size(), &opts, &error),
                                                                     &ufbx_free_scene);
  if (!scene) return bad(std::string(error.description.data, error.description.length));

  // Bones sorted by depth (stable), so every parent comes before its children whatever the scene order.
  std::vector<const ufbx_node*> bones;
  for (std::size_t i = 0; i < scene->nodes.count; ++i)
    if (scene->nodes.data[i]->bone) bones.push_back(scene->nodes.data[i]);
  // The largest bone tree goes first: only bone 0 carries root motion, and a prop or helper root must not take it.
  auto top = [](const ufbx_node* n) {
    while (n->parent && n->parent->bone) n = n->parent;
    return n;
  };
  std::unordered_map<const ufbx_node*, int> tree_size;
  for (const ufbx_node* n : bones) ++tree_size[top(n)];
  std::stable_sort(bones.begin(), bones.end(), [&](const ufbx_node* a, const ufbx_node* b) {
    if (a->node_depth != b->node_depth) return a->node_depth < b->node_depth;
    return tree_size[top(a)] > tree_size[top(b)];
  });
  Rig rig;
  std::vector<ufbx_transform> world;
  std::unordered_map<const ufbx_node*, std::int16_t> index;
  for (const ufbx_node* n : bones) {
    if (rig.names.size() == kMaxRigBones) return bad("more than 1024 bones");
    const ufbx_transform w = ufbx_matrix_to_transform(&n->node_to_world);
    const double s = w.scale.x;
    if (std::fabs(w.scale.y - s) > kScaleTolerance * s || std::fabs(w.scale.z - s) > kScaleTolerance * s)
      return bad("bone '" + std::string(n->name.data, n->name.length) + "' has non-uniform scale");
    std::int16_t parent = -1;
    for (const ufbx_node* p = n->parent; p; p = p->parent)
      if (const auto it = index.find(p); it != index.end()) {
        parent = it->second;
        break;
      }
    index[n] = static_cast<std::int16_t>(rig.names.size());
    rig.names.emplace_back(n->name.data, n->name.length);
    rig.parents.push_back(parent);
    world.push_back(w);
  }
  if (rig.names.empty()) return bad("no skeleton (no bone nodes)");

  // Local bind from world transforms, so scale and non-bone nodes in between fold in.
  for (std::size_t b = 0; b < world.size(); ++b) {
    const Vec3 t{static_cast<float>(world[b].translation.x), static_cast<float>(world[b].translation.y),
                 static_cast<float>(world[b].translation.z)};
    const Quat r = normalize(Quat{static_cast<float>(world[b].rotation.w), static_cast<float>(world[b].rotation.x),
                                  static_cast<float>(world[b].rotation.y), static_cast<float>(world[b].rotation.z)});
    if (rig.parents[b] < 0) {
      rig.bind_t.push_back(t);
      rig.bind_r.push_back(r);
      continue;
    }
    const auto p = static_cast<std::size_t>(rig.parents[b]);
    const Quat pr = normalize(Quat{static_cast<float>(world[p].rotation.w), static_cast<float>(world[p].rotation.x),
                                   static_cast<float>(world[p].rotation.y), static_cast<float>(world[p].rotation.z)});
    const Vec3 pt{static_cast<float>(world[p].translation.x), static_cast<float>(world[p].translation.y),
                  static_cast<float>(world[p].translation.z)};
    rig.bind_t.push_back(rotate(conjugate(pr), t - pt));
    rig.bind_r.push_back(normalize(conjugate(pr) * r));
  }
  return rig;
}

Result<Rig> load_fbx(const std::filesystem::path& path) {
  auto bytes = read_file(path);
  if (!bytes) return std::unexpected(bytes.error());
  return import_fbx(*bytes);
}

}  // namespace chaos
