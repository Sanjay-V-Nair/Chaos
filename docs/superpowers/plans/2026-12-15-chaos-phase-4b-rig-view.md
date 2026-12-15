# Phase 4b Rig View Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Show the loaded FBX rig's skinned meshes with materials and textures in the viewport, let the owner reassign textures and colours, and give the app an Unreal-style default window layout.

**Architecture:** `rig` reads meshes, skins them on the CPU and finds texture files; `project` adds two material commands; `app` decodes images with ImageIO, adds a depth buffer and a textured `MeshRenderer`, a Materials window and a DockBuilder layout. The mesh is view-only: clip, codec and RIGS are unchanged.

**Tech Stack:** C++23, ufbx v0.24.0, Vulkan 1.3 (dynamic rendering), Dear ImGui 1.92 docking, macOS ImageIO, Catch2 v3.

**Spec:** `docs/superpowers/specs/2026-12-15-chaos-phase-4b-rig-view-design.md` (parent: `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` §9.1, §15)

## Global Constraints

- No new third-party dependency (ImageIO is a system framework).
- Single-purpose functions; MVC split; every user edit is a logged, undoable command.
- Run ctest serially (`ctest --preset debug`, no `-j`).
- Never commit `SampleTests/` or `.DS_Store`.
- The mesh never changes the clip, codec output or RIGS chunk.
- Branch `phase4b-rig-view` from `main`.

## Review Focus

1. A rig whose FBX has no meshes: rig loads as before, viewport shows bones only, Materials window says "No meshes".
2. A texture file that exists but fails to decode (wrong extension, truncated): material shows "unreadable", colour only, rig still loads.
3. Window resize and minimize with the depth image: no validation error, no crash on swapchain recreate.
4. Undo of `set_rig` restores material overrides along with bone fixes.
5. A mesh vertex weighted only to bones not in the rig: stays at bind pose, no NaN.

---

### Task 1: Docs — phase split and status

**Files:** Modify `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` (§9.1, §15), `docs/PROJECT_STATUS.md` (phase table), `reports/chaos-engine-blueprint.html` (phase table).

- [ ] Step 1: §15 row 4 becomes 4a Rig, 4b Rig view (mesh, materials, layout), 4c Similarity; §9.1 says meshes are shown skinned with base-colour textures. Status table and blueprint table get the same three rows (4b "In progress", 4c "Not started").
- [ ] Step 2: Commit `docs: phase 4b rig view design and plan` (also adds this plan and the design doc).

### Task 2: Mesh import and skinning

**Files:** Create `src/rig/rig_mesh.h`, `src/rig/rig_mesh.cpp` (in `chaos_rig_import`); modify `tests/rig/fbx_text.h` (optional skinned triangle); create `tests/rig/test_rig_mesh.cpp`.

**Interfaces — Produces:**
```cpp
struct RigMaterial { std::string name; Vec3 color; std::string texture; };  // texture: FBX file name as written, "" none
struct MeshPart { std::uint32_t first, count, material; };                  // index range
struct RigMesh {
  std::vector<Vec3> positions, normals;               // world bind, metres
  std::vector<std::array<float, 2>> uvs;              // V flipped (Vulkan)
  std::vector<std::array<std::int16_t, 4>> joints;    // rig bone, -1 unused
  std::vector<std::array<float, 4>> weights;          // sum 1, or all 0 = static
  std::vector<std::uint32_t> indices;
  std::vector<MeshPart> parts;
  std::vector<RigMaterial> materials;
};
Result<RigMesh> import_fbx_mesh(std::span<const std::byte> bytes, const Rig& rig);
Result<RigMesh> load_fbx_mesh(const std::filesystem::path& path, const Rig& rig);
struct SkinnedVertices { std::vector<Vec3> positions, normals; };
// pose: world transform of every rig bone (object_space of a rig clip frame).
SkinnedVertices skin_mesh(const RigMesh& mesh, const Rig& rig, std::span<const Xform> pose);
```

- [ ] Step 1: Tests (RED): `fbx_text` gains `FbxMesh{ bone index; material name; texture path }` producing a one-triangle mesh skinned 100% to that bone, a Material and a Texture.
  - "fbx mesh imports one skinned triangle": 3 vertices, indices {0,1,2}, one part with material 0, `materials[0].name == "Skin"`, `materials[0].texture == "C:\\tex\\body.png"`, joints[i][0] == the bone, weights[i][0] == 1.
  - "fbx without meshes imports an empty mesh": `mixamo_fbx_nodes()` file → positions empty, no error.
  - "skin_mesh at bind pose returns bind positions" (bind world pose → positions equal within 1e-5).
  - "skin_mesh follows a rotated bone": rotate the bone 90° about Y in the pose → vertex rotates about the bone origin.
  - "unweighted vertex stays at bind" (weights all 0).
- [ ] Step 2: Run `ctest --preset debug -R "fbx mesh|skin_mesh|unweighted"`; expect FAIL (no `rig_mesh.h`).
- [ ] Step 3: Implement. ufbx load opts as `import_fbx`; triangulate each face (`ufbx_triangulate_face`); per corner read `vertex_position`, `vertex_normal`, `vertex_uv` (V → 1−V); positions/normals through the mesh instance's `geometry_to_world` (normal via `ufbx_get_compatible_matrix_for_normals`). Skin: per vertex `skin_deformer->vertices[v]` weights, top 4, renormalize; cluster bone node → rig index by name, walking `parent` until a rig name matches; no match → weight dropped. Over 2,000,000 corners → `invalid_argument`. Skinning: `M_b = pose[b] · inverse(rig_world_bind[b])`, positions weighted sum, normals rotated and normalized.
- [ ] Step 4: Tests PASS; full suite green.
- [ ] Step 5: Commit `feat(rig): import skinned FBX meshes and skin them on the CPU`.

### Task 3: Texture lookup

**Files:** Create `src/rig/texture_find.h`, `.cpp` (in `chaos_rig_import`); `tests/rig/test_texture_find.cpp`.

**Produces:**
```cpp
std::string texture_file_name(std::string_view fbx_path);   // last component, '\' or '/'
std::optional<std::filesystem::path> find_texture(const std::filesystem::path& fbx_dir, std::string_view file_name);
std::vector<std::filesystem::path> texture_candidates(const std::filesystem::path& fbx_dir);  // sorted
```
- [ ] Step 1: Tests (RED), in a temp folder: `texture_file_name("D:\\a\\b\\X.png") == "X.png"`, `("../w/y z.png") == "y z.png"`; `find_texture` finds `Textures/x.PNG` for "x.png", prefers the FBX folder over a subfolder, returns nullopt past depth 3; `texture_candidates` lists only .png/.jpg/.jpeg/.tga/.tif/.tiff/.psd/.bmp, sorted.
- [ ] Step 2: FAIL; Step 3: implement with `recursive_directory_iterator` (skip permission errors, depth ≤ 3, ≤ 10,000 entries), breadth order by depth; Step 4: PASS + suite.
- [ ] Step 5: Commit `feat(rig): find FBX textures by file name under the rig folder`.

### Task 4: Material commands

**Files:** Modify `src/project/session.h/.cpp`; `tests/project/test_session.cpp`.

**Produces:**
```cpp
struct MaterialOverride { std::string material; std::optional<std::string> texture; std::optional<Vec3> color; };
// SessionModel: std::vector<MaterialOverride> material_overrides;  // one per material
std::unique_ptr<Command> make_set_material_texture(SessionModel&, std::string material, std::string path);  // "" = no texture
std::unique_ptr<Command> make_set_material_color(SessionModel&, std::string material, Vec3 rgb);
```
Log forms: `set_material_texture <material>\t<path|->`, `set_material_color <material>\t<r> <g> <b>`.
- [ ] Step 1: Tests (RED): round-trip both through the registry; undo restores the previous override; colour outside 0..1 or a missing tab is `invalid_argument`; `set_rig` clears overrides and its undo restores them.
- [ ] Step 2–4: FAIL, implement (texture and colour of one override merge into one entry per material), PASS + suite.
- [ ] Step 5: Commit `feat(project): material texture and colour overrides as commands`.

### Task 5: Image decode

**Files:** Create `src/app/image_file.h/.cpp`; link `-framework ImageIO -framework CoreGraphics -framework CoreFoundation`; `tests/app/test_image_file.cpp`.

**Produces:** `struct RgbaImage { int width, height; std::vector<std::uint8_t> rgba; }; Result<RgbaImage> load_image(const std::filesystem::path&);`
- [ ] Step 1: Tests (RED): a 2×1 PNG written by the test (ImageIO `CGImageDestination` helper in the test) decodes to its two pixels; a text file named `.png` is `invalid_argument`; a missing file is `io`.
- [ ] Step 2–4: FAIL, implement (draw into an RGBA8 premultiplied-last bitmap context, then un-premultiply; side > 8192 → `invalid_argument`), PASS + suite.
- [ ] Step 5: Commit `feat(app): decode texture images with ImageIO`.

### Task 6: Controller and model

**Files:** Modify `src/app/ui/app_model.h`, `app_controller.h/.cpp`; `tests/app/test_app_controller.cpp`.

**Produces:**
```cpp
struct MaterialView { std::string name; Vec3 color; std::string texture_path; bool found, readable, overridden; };
// AppModel: std::optional<RigMesh> rig_mesh; std::vector<MaterialView> materials;
//           std::vector<std::optional<RgbaImage>> textures;  // by material
//           std::vector<std::filesystem::path> texture_candidates; std::uint64_t mesh_version = 0; bool show_bones = true;
void AppController::set_material_texture(std::string material, std::string path);  // command, then refresh materials
void AppController::set_material_color(std::string material, Vec3 rgb);
void AppController::set_show_bones(bool on);
```
- [ ] Step 1: Test (RED) "controller shows rig materials and assigns a texture": project with the Task 2 fixture FBX next to a written `body.png` → `materials[0].found`, `textures[0]` 2×1; `set_material_texture("Skin", "")` → texture gone, `mesh_version` bumped, undo brings it back; a material texture pointing at a text file → `readable == false`, rig still loaded.
- [ ] Step 2–4: FAIL; implement `refresh_materials()` (resolve override → `find_texture` → none; decode only changed paths through a path→image cache) called from `rebake_rig`; mesh re-read only when `rig_path` changes; PASS + suite.
- [ ] Step 5: Commit `feat(app): rig mesh, materials and textures in the model`.

### Task 7: Depth buffer and mesh renderer

**Files:** Modify `src/app/vk_context.h/.cpp`, `skeleton_renderer.cpp`, `imgui_layer.cpp`, `main.cpp`, `src/app/CMakeLists.txt`; create `src/app/mesh_renderer.h/.cpp`, `shaders/mesh.vert`, `shaders/mesh.frag`; `tests/app/test_mesh_renderer.cpp`.

**Produces:**
```cpp
VkFormat VkContext::depth_format() const;  // VK_FORMAT_D32_SFLOAT
class MeshRenderer {
 public:
  static Result<std::unique_ptr<MeshRenderer>> create(const VkContext&, VkFormat color, VkFormat depth);
  Result<void> upload(const RigMesh&, std::span<const std::optional<RgbaImage>> textures, std::span<const Vec3> colors);  // waits idle
  void set_pose(const SkinnedVertices&);  // inside RecordFn
  void record(VkCommandBuffer, VkExtent2D, const Mat4& view_proj);
};
```
- [ ] Step 1: Test (RED) on a headless context: create with `VK_FORMAT_B8G8R8A8_UNORM` + D32, upload the fixture mesh with one 2×1 texture and one missing → succeeds; upload of an empty mesh succeeds (draws nothing).
- [ ] Step 2–4: FAIL; implement (depth image + view created with the swapchain, transitioned each frame, `loadOp` clear 1; line pipeline and ImGui `PipelineRenderingCreateInfo` get `depthAttachmentFormat`, depth test off; mesh pipeline depth test/write on, back-face culling off, push constant view_proj + colour index via descriptor per part); PASS + suite + `probe`.
- [ ] Step 5: Wire `main.cpp`: re-upload on `mesh_version` change; when `show_rig && rig_mesh && rig_clip`: `object_space` of the rig clip frame → `skin_mesh` → `set_pose` → `record`; lines after (bones only if `show_bones`).
- [ ] Step 6: Commit `feat(app): draw the skinned rig mesh with textures`.

### Task 8: Materials window, Bones checkbox, default layout

**Files:** Modify `src/app/ui/panels.h/.cpp`; create `src/app/ui/layout.h/.cpp`; `tests/app/test_layout.cpp`.

**Produces:** `void build_default_layout(ImGuiID dockspace, ImVec2 size);` and `inline constexpr std::array kLayout{...}` (window name → area: Left, Right top, Right bottom, Bottom).
- [ ] Step 1: Test (RED) with a headless ImGui context (`io.DisplaySize = {1600, 900}`, font atlas built): after `build_default_layout`, each window in `kLayout` has a docked settings entry whose node is the expected area; the central node has no window.
- [ ] Step 2–4: FAIL; implement DockBuilder split (left 0.18, right 0.25, right split down 0.45, bottom 0.28); `Panels::draw` builds it when the dockspace node is not split or after Window → Reset layout; Materials window and Bones checkbox as the design says; PASS + suite.
- [ ] Step 5: Commit `feat(app): materials window and Unreal-style default layout`.

### Task 9: Gate

- [ ] Run the app with `SampleTests/Rigs/Main_Rig.fbx` on Landing.mp4: mesh visible and moving, 4 textures found, 2 missing listed. Screenshot for the owner. Record in `docs/PROJECT_STATUS.md` (4b "Built; owner check pending"), commit `docs(status): phase 4b gate`.
