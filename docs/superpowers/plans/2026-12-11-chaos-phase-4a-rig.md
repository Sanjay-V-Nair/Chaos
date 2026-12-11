# Chaos Phase 4a (Rig) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Load a humanoid FBX rig, map its bones to the canonical skeleton, play the solved clip on it in the viewport, and export the rig-space motion in an ancillary `RIGS` chunk.

**Architecture:** A new `rig` module (depends on `core` and `codec`) holds the rig model, the ufbx importer, the bone mapper and the retargeter. `codec` gains the `RIGS` chunk as an embedded v1 container plus a bone map, so it still knows nothing about the canonical skeleton. `project` stores the rig choice and mapping fixes as replayable commands; `app` shows the rig and the mapping table.

**Tech Stack:** C++23, ufbx (MIT, FetchContent, pinned tag), Catch2, libFuzzer.

**Spec:** `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` (§7.3, §9.1, §9.2, §10.2, §12, §13, §15). Phase 4 is split by owner decision (2026-12-11): **4a** rig (this plan), **4b** similarity scores, score timeline, Levenberg-Marquardt refinement with Ceres, auto-tune.

## Owner decisions (2026-12-11)

- D1: Split phase 4 into 4a (rig) and 4b (similarity), each with its own gate.
- D2: The 4b solver uses Ceres, as in the spec.
- D3: ufbx is fetched from github.com/ufbx/ufbx at a pinned release tag.
- D4: The owner provides the gate rig in `SampleTests/Rigs/` (not committed). Tests build small rigs in code.

## Global Constraints

- Conventions: right-handed, Y up, Z forward, metres, seconds (§7.3). The importer converts every FBX to these.
- Canonical skeleton: the 22 body bones in `src/solve/skeleton.h` (fingers come later). Canonical bind = T-pose facing +Z, identity rotations.
- Reject FBX files with no skeleton, cycles or non-uniform scale with a message naming the problem (§9.1, §12).
- Bone map ambiguous: ask the user to confirm (§12). The confirmed mapping is saved per rig (§9.2).
- `RIGS` is ancillary: a reader that ignores it still gets the canonical clip (§10.2).
- Codec limits still apply to the rig clip: 1..1024 bones, frames × bones ≤ 2^24.
- No new learned model. Determinism per machine and build.
- Never commit `SampleTests/` or `.DS_Store`. Run ctest serially.

## Review Focus

1. **A rig whose bind pose is an A-pose, not a T-pose:** the retargeted clip still points every mapped bone the way the canonical bone points. Test in Task 3.
2. **A rig with extra bones** (twist bones, a `Root` above Hips, a 2-bone spine, end-site bones): extras keep their bind pose, mapping skips them, Hips is still found. Tests in Tasks 2 and 3.
3. **An FBX in centimetres and Z-up** (common 3ds Max export): bone lengths come out in metres, Y up. Test in Task 1.
4. **A rig with unhelpful names** (`joint1`..`joint30`): topology and bind directions alone map the limbs, and the result is flagged ambiguous. Test in Task 2.
5. **A hostile `RIGS` chunk** (bad inner container, map index past the rig's bone count): the canonical clip still decodes; `decode_rig` fails cleanly. Test in Task 4.

---

### Task 1: ufbx and the FBX importer

**Files:**
- Create: `cmake/Ufbx.cmake`, `src/rig/CMakeLists.txt`, `src/rig/rig.h`, `src/rig/rig.cpp`, `src/rig/fbx_import.h`, `src/rig/fbx_import.cpp`
- Modify: `CMakeLists.txt` (include Ufbx.cmake, `add_subdirectory(src/rig)` after `src/codec`), `tests/CMakeLists.txt`
- Test: `tests/rig/test_fbx_import.cpp`, `tests/rig/fbx_text.h` (ASCII FBX 7.4 builder for tests)

**Interfaces:**
- Produces:
  - `struct Rig { std::vector<std::string> names; std::vector<std::int16_t> parents; std::vector<Vec3> bind_t; std::vector<Quat> bind_r; }` (local bind transform; parents come first; metres, Y up).
  - `std::vector<Xform> rig_world_bind(const Rig&)` (reuse `Xform` from `codec/error_metric.h`).
  - `Result<Rig> import_fbx(std::span<const std::byte> bytes)` and `Result<Rig> load_fbx(const std::filesystem::path&)`.

- [ ] **Step 1: Write the failing tests** in `[fbx]`:
  - "a three-bone FBX imports names, parents and offsets": Hips → Spine → Head, LimbNodes 10 units apart, `UnitScaleFactor` 1 (cm) → offsets 0.1 m.
  - "Z-up centimetre FBX comes out Y-up metres": `UpAxis` 2, a bone offset along +Z of 50 units → +Y 0.5 m.
  - "an FBX with no bones is rejected": error message contains "no skeleton".
  - "non-uniform scale is rejected": a LimbNode with `Lcl Scaling` (1, 2, 1) → message contains "non-uniform scale".
  - "a null node above Hips is not a bone": `Armature` null → Hips is the root (parent −1).
- [ ] **Step 2: Run** `./build/debug/tests/chaos_tests "[fbx]"`. Expected: link failure (no `import_fbx`).
- [ ] **Step 3: Implement.** `Ufbx.cmake`: FetchContent `ufbx/ufbx`, pinned tag (latest release at implementation time, recorded in the ledger), static lib `ufbx` from `ufbx.c`. `import_fbx` loads with `ufbx_load_memory`, target axes right-handed Y-up, target unit metres, `space_conversion = UFBX_SPACE_CONVERSION_MODIFY_GEOMETRY`. Bones = nodes with a bone attribute; parent = nearest bone ancestor. Bind = the node's local transform. Reject: no bones, more than 1024 bones, any bone scale with components differing by > 1e-3.
- [ ] **Step 4: Run** `[fbx]`. Expected: pass.
- [ ] **Step 5: Commit** `feat(rig): ufbx FBX import into a Rig`.

### Task 2: Bone mapping

**Files:**
- Create: `src/rig/bone_map.h`, `src/rig/bone_map.cpp`, `src/rig/hungarian.h`, `src/rig/hungarian.cpp`
- Test: `tests/rig/test_bone_map.cpp`, `tests/rig/test_hungarian.cpp`

**Interfaces:**
- Consumes: `Rig`, `kBoneNames`, `kBoneParents`, `anthropometric_skeleton` (solve).
- Produces:
  - `std::vector<int> hungarian(std::span<const float> cost, std::size_t rows, std::size_t cols)` (min-cost assignment, rows ≤ cols, row → col).
  - `struct BoneMap { std::array<std::int16_t, kBoneCount> rig_bone; std::array<float, kBoneCount> cost; bool ambiguous; }` (−1 = unmapped).
  - `BoneMap map_bones(const Rig&)`.
  - `std::string normalized_bone_name(std::string_view)` (lower-case; strips `mixamorig:`, `Bip01 `, `Bip001 `, namespaces before `:`, `_`, `.` and spaces; maps `l`/`left`, `r`/`right` side tokens).

- [ ] **Step 1: Write the failing tests** in `[bonemap]` and `[hungarian]`:
  - Hungarian: a 3×3 matrix with known optimum; a 2×4 rectangular case; ties pick the lowest column index.
  - "Mixamo names map all 22 bones": `mixamorig:Hips` … `mixamorig:RightToeBase`; not ambiguous.
  - "Bip01 names map": `Bip01 Pelvis`, `Bip01 Spine1`, `Bip01 L Thigh`, …
  - "Unity names map 1:1".
  - "a 2-bone spine leaves UpperChest unmapped" and "twist bones and a Root above Hips are skipped".
  - "joint1..joint30 maps limbs by topology and is flagged ambiguous": a T-pose rig with generic names; left/right decided by bind X sign (+X = left); `ambiguous == true`.
- [ ] **Step 2: Run** `"[bonemap],[hungarian]"`. Expected: link failure.
- [ ] **Step 3: Implement.** Cost per (canonical bone c, rig bone r) = name term (0 alias match, 0.5 shared token such as `arm`/`leg`/`foot`, 1 otherwise) + chain term (|depth below Hips(r) − depth(c)| / 4, side mismatch adds 1) + direction term (1 − cos between r's bind direction to its first child and c's T-pose direction, rig bones first rotated into the canonical facing). Hips = the bone whose subtree holds both legs and the spine (≥ 3 child chains), name match preferred. Add one dummy column per canonical bone at cost 1.5 (= unmapped). `ambiguous` when any mapped cost > 1.0 or the second-best assignment (Hungarian with the chosen pair forbidden, per bone) is within 0.1.
- [ ] **Step 4: Run.** Expected: pass.
- [ ] **Step 5: Commit** `feat(rig): bone mapping by name, topology and bind direction`.

### Task 3: Retarget onto the rig

**Files:**
- Create: `src/rig/retarget.h`, `src/rig/retarget.cpp`
- Test: `tests/rig/test_retarget.cpp`

**Interfaces:**
- Consumes: `Rig`, `BoneMap`, `Clip`, `object_space` (codec/error_metric.h).
- Produces: `Result<Clip> retarget(const Clip& canonical, const Rig&, const BoneMap&)` → a Clip on the rig skeleton (rig names, parents, bind offsets), same frames, rate, contacts and meta; confidence copied from the mapped canonical bone (1 for unmapped).

- [ ] **Step 1: Write the failing tests** in `[retarget]`:
  - "the canonical bind pose puts a T-pose rig in its bind pose".
  - "an A-pose rig points each mapped bone along the canonical bone": random canonical poses; for every mapped bone with a mapped child, cosine(rig world direction, canonical world direction) ≥ 0.9999.
  - "unmapped bones keep their bind rotation".
  - "root translation scales by rig hips height over canonical hips height".
  - "a canonical bone count other than 22 is rejected".
- [ ] **Step 2: Run** `"[retarget]"`. Expected: link failure.
- [ ] **Step 3: Implement.** Per mapped bone b: S_b = shortest rotation taking b's rig bind world direction to the canonical T-pose direction; rig world rotation W_r(f) = W_c(f) · S_b · B_r(b), where W_c is the canonical bone's world rotation and B_r the rig bind world rotation. Unmapped bones keep their bind local rotation. Local = parent world⁻¹ · world. Rig root translation = canonical Hips translation × (rig hips height / canonical hips height).
- [ ] **Step 4: Run.** Expected: pass.
- [ ] **Step 5: Commit** `feat(rig): retarget canonical motion onto a mapped rig`.

### Task 4: The `RIGS` chunk

**Files:**
- Modify: `src/codec/clip_codec.h`, `src/codec/clip_codec.cpp`, `docs/format/chaos-container.md`, `fuzz/fuzz_container.cpp` (known list), `fuzz/fuzz_clip.cpp` (known list)
- Test: `tests/codec/test_clip_codec.cpp`

**Interfaces:**
- Produces:
  - `struct RigMotion { Clip clip; std::vector<std::int16_t> map; }` (map: canonical bone index → rig bone, −1 unmapped).
  - `encode_clip(const Clip&, const CodecSettings& = {}, const RigMotion* rig = nullptr)`.
  - `Result<std::optional<RigMotion>> decode_rig(std::span<const std::byte> file)` (nullopt when no `RIGS`).
  - `RIGS` payload: u16 layout 1, u16 map count M, M × i16, u32 inner size, then a complete v1 `.chaos` container of the rig clip (its own SKEL/TRAK/SEGM/CONF/CNTC). Flags: ancillary.

- [ ] **Step 1: Write the failing tests** in `[codec]`:
  - "RIGS round-trips the rig clip within 0.01 cm and the map exactly".
  - "decode_clip ignores RIGS and returns the canonical clip".
  - "hostile RIGS: inner container broken / map index ≥ rig bones / inner size past payload → decode_rig fails, decode_clip still succeeds".
- [ ] **Step 2: Run** `"[codec]"`. Expected: compile failure (no `RigMotion`).
- [ ] **Step 3: Implement**, then document the payload in the format doc and the spec §10.2 row.
- [ ] **Step 4: Run** `"[codec]"`. Expected: pass.
- [ ] **Step 5: Commit** `feat(codec): RIGS chunk with rig-space motion and bone map`.

### Task 5: Rig in the project, bake and CLI

**Files:**
- Modify: `src/project/session.h/.cpp`, `src/project/project.h/.cpp`, `src/project/analyze.h/.cpp`, `src/project/CMakeLists.txt` (link `chaos_rig`), `src/app/bake_cli.cpp`, `docs/` CLI usage
- Test: `tests/project/test_session.cpp`, `tests/project/test_analyze.cpp`

**Interfaces:**
- Produces:
  - `SessionModel::rig_path` (`std::string`, empty = none), `SessionModel::bone_fixes` (`std::vector<std::pair<int, std::string>>`: canonical bone → rig bone name, `""` = unmapped).
  - Commands: `set_rig <path>` (empty clears), `map_bone <canonical name> <rig bone name|->`; both undoable and in the registry.
  - `BoneMap apply_fixes(BoneMap, const Rig&, std::span<const std::pair<int, std::string>>)` (in `rig/bone_map.h`).
  - `Result<std::optional<RigMotion>> bake_rig(const Clip& canonical, const SessionModel&)` (in `analyze.h`; nullopt without a rig).
  - CLI: `--rig <file.fbx>` writes `RIGS`; prints mapped bone count and "ambiguous" when flagged.

- [ ] **Step 1: Write the failing tests**: command round-trip and replay for `set_rig` / `map_bone`; `bake_rig` with an in-code rig written to a temp FBX gives 22 mapped bones; a fix to `-` unmaps a bone.
- [ ] **Step 2: Run** `"[session],[analyze]"`. Expected: compile failure.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Expected: pass.
- [ ] **Step 5: Commit** `feat(project): rig choice and bone fixes as commands; bake --rig`.

### Task 6: Rig in the app

**Files:**
- Modify: `src/app/ui/app_model.h`, `src/app/ui/app_controller.h/.cpp`, `src/app/ui/panels.cpp`, `src/app/main.cpp` (viewport lines)
- Test: `tests/app/test_app_controller.cpp`

**Interfaces:**
- Produces:
  - `AppModel::rig` (`std::optional<Rig>`), `AppModel::bone_map` (`std::optional<BoneMap>`), `AppModel::rig_clip` (`std::optional<Clip>`), `AppModel::show_rig` (bool).
  - `AppController::load_rig(path)`, `AppController::map_bone(int canonical, std::string rig_name)`, both commands, then re-bake.
  - Rig panel: path field + Load, the 22-row mapping table with a combo per row, a yellow "Check the mapping" banner when ambiguous, "Show rig" checkbox. Export writes `RIGS` when a rig is loaded.

- [ ] **Step 1: Write the failing test**: "controller loads a rig, maps it and exports RIGS" (temp FBX from Task 1's builder; export; `decode_rig` finds 22 mapped bones).
- [ ] **Step 2: Run** `"[app]"`. Expected: compile failure.
- [ ] **Step 3: Implement.** The viewport draws `rig_clip` joints when `show_rig`, else the canonical clip.
- [ ] **Step 4: Run.** Expected: pass. Then launch the app and load a test rig to check it draws.
- [ ] **Step 5: Commit** `feat(app): load an FBX rig, fix its mapping, view and export it`.

### Task 7: FBX importer fuzzing

**Files:**
- Create: `fuzz/fuzz_fbx.cpp`, `fuzz/corpus_fbx/` (seeds from the test builder: ASCII rigs)
- Modify: `fuzz/CMakeLists.txt`, `docs/PROJECT_STATUS.md`

- [ ] **Step 1:** Target calls `import_fbx` on the bytes and `map_bones` on success.
- [ ] **Step 2: Run** `./build/fuzz/fuzz/fuzz_fbx -max_total_time=900 <scratch> fuzz/corpus_fbx`. Expected: no crash.
- [ ] **Step 3: Commit** `test(rig): 15-minute FBX importer fuzz run`.

### Task 8: Gate

- [ ] **Step 1:** With the owner's FBX in `SampleTests/Rigs/`: `chaos_app --bake SampleTests/Landing.mp4 <scratch>/landing <scratch>/landing.chaos --rig SampleTests/Rigs/<file>.fbx`. Expected: 22 mapped bones (or the ambiguous list), file written.
- [ ] **Step 2:** In the app: open the project, load the rig, "Show rig" plays the landing on the rig. Screenshot for the owner.
- [ ] **Step 3:** Record results in `docs/PROJECT_STATUS.md` (phase 4a row, rig name, mapped count, any fixes needed). Commit `docs(status): phase 4a gate`.
