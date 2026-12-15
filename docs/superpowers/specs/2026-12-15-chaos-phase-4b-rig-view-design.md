# Phase 4b: rig view (mesh, materials, layout) — design

Date: 2026-12-15. Parent spec: `2026-12-08-chaos-engine-design.md` (§9.1 allows meshes "for an optional preview").

## Intent

When the owner loads an FBX rig, they see the whole character in the viewport: its skinned meshes with their
materials and textures, moving with the retargeted clip. This turns the phase 4a check ("does the motion look right
on my character?") into a real visual check. The owner can fix the textures the FBX points at, because FBX files
from other machines reference paths that do not exist here. The window layout follows Unreal Engine's style: the
viewport stays free in the centre, with docked windows around it and a default arrangement that can be restored.

The similarity solver, score timeline and auto-tune (spec §9.3) move to phase 4c.

## Goals

- Show every skinned mesh of the rig, posed by the rig clip on the playback frame, lit, with base-colour textures.
- A Materials window: one row per FBX material with its colour, texture file and found/missing state; assign a
  texture file or change the colour. Each change is an undoable command saved in the project.
- Find textures without help when the files sit next to the FBX or in a folder under it, matched by file name.
- A default docked layout in Unreal style, built on first run and by Window → Reset layout.

## Non-goals

- Normal, specular, roughness or emissive maps; blend shapes; lights or shadows beyond one fixed light.
- Writing anything back into the FBX file.
- GPU skinning.
- Meshes without a skin that belong to no rig bone are drawn static in bind pose (not attached to anything).

## Anti-goals

- The viewport stops being deterministic or the bake output changes: the mesh is view-only and never touches the
  clip, the codec or the RIGS chunk.
- A missing or broken texture stops the rig from loading: it shows the material colour and "missing" instead.

## Constraints

- No new third-party library: textures decode with macOS ImageIO (PNG, JPEG, TGA, TIFF, PSD, BMP).
- Single-purpose functions; MVC split (AppModel, Panels, AppController); every edit is a logged, undoable command.
- Vulkan 1.3 with dynamic rendering, as today.

## Approaches

- **A. CPU skinning each frame, one textured lit pipeline (chosen).** About 50k corner vertices on the sample rig:
  a few milliseconds per frame on one core. Simple, testable without a GPU.
- B. GPU skinning in the vertex shader. Faster but needs a bone buffer and more descriptors; not needed at this size.

Textures: ImageIO (chosen; no dependency) over stb_image (new download).

## Design

### Mesh import (`rig`)

`import_fbx_mesh(bytes, rig) -> Result<RigMesh>` reads every mesh with ufbx in the same space as `import_fbx`
(metres, Y up, right-handed, geometry converted). Each triangle corner becomes one vertex: world bind position,
normal, UV (V flipped for Vulkan), up to 4 rig bones with weights (largest four, renormalized). A skin cluster's
bone is matched to the rig by node name, walking up to the nearest rig bone. Each mesh part keeps its material
index. Materials carry name, base colour and the FBX texture file name. More than 2,000,000 corner vertices is an
error.

`skin_mesh(mesh, rig, pose) -> SkinnedVertices` poses positions and normals with linear blend skinning, using
`pose_world[b] · bind_world[b]⁻¹`. A vertex with no weights keeps its bind position.

### Texture lookup (`rig`)

`texture_file_name(fbx_path)` takes the last component of a path written on any OS (`\` or `/`).
`find_texture(fbx_dir, file_name)` looks for that name, case-insensitive, in the FBX folder, then in folders
under it (up to 3 levels deep, at most 10,000 entries scanned). `texture_candidates(fbx_dir)` lists the image files
in the same search, for the Materials window's picker.

### Session commands (`project`)

- `set_material_texture <material>\t<path|->`: overrides the texture for that material; `-` removes the texture.
- `set_material_color <material>\t<r> <g> <b>`: colour override, each 0..1.
- `set_rig` also clears both overrides, as it already clears bone fixes.

### Image decode (`app`)

`load_image(path) -> Result<RgbaImage>`: ImageIO into RGBA8, sRGB, largest side at most 8192.

### Controller and model (`app`)

AppModel gains `rig_mesh`, `materials` (per material: name, colour, resolved texture path, found flag, override
flags), `textures` (decoded images, by material), `texture_candidates`, `mesh_version` (bumped when the mesh,
textures or colours change) and `show_mesh`. The mesh is re-read only when the rig path changes; materials are
resolved on every rig rebake; images are decoded only when their resolved path changes. New controller calls:
`set_material_texture`, `set_material_color`, `set_show_mesh`.

### Rendering (`app`)

VkContext gains a depth image (D32_SFLOAT), recreated with the swapchain, cleared to 1 each frame. The line pipeline
and the ImGui pipeline declare the depth format. Lines are depth-tested without writing depth, so the mesh hides the
floor grid; untick "Mesh" to see the bones inside (changed during build: lines over the mesh put the grid over the
character).
`MeshRenderer` owns a static index and UV buffer, per-frame position and normal buffers, one texture and descriptor
set per material (a 1×1 white texture when none) and a lit pipeline (base colour × texture × (0.35 + 0.65 ·
Lambert), light fixed over the camera's shoulder). The main loop draws the mesh when `show_rig` is on, then lines.

### Windows and layout (`app`)

- Materials window (new): rows of colour swatch (edits on release), name, texture file, found/missing, and a picker
  listing the found image files, "(none)" and a path field with Assign.
- Rig window gains a "Mesh" checkbox.
- Main menu bar: Window → Reset layout. The arrangement is saved per user in
  `~/Library/Application Support/Chaos Engine/layout.ini`; the status bar is a viewport side bar below the docks.
- Event log (added during 4b, after a crash on rig load): every run of the app writes
  `~/Library/Logs/Chaos Engine/chaos-<start time>-<pid>.log`, newest 20 kept. One line per event, all levels, flushed
  per line: start (args, cwd), GPU, every user action with its arguments, every command executed / undone / redone,
  job start and finish with duration, every status line, rig, mesh and texture reads with sizes and timings, mesh
  uploads, swapchain recreates, window events, layout builds, exit code. A fatal signal or `std::terminate` writes the
  cause and a backtrace; sanitizer reports go to `<log>.sanitizer.<pid>` beside it.
- Default layout, built when the dockspace has no saved split or on reset:
  left 18% Project, Subject, Export; right 25% split into Rig (top 45%, the Outliner position) and Materials,
  Contacts (bottom, the Details position); bottom 28% of the centre Video, Playback; the centre stays empty.

## Left to the builder

Exact light direction and ambient level, UI spacing, buffer sizes, the test FBX fixture contents.
