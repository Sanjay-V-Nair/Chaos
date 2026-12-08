# Chaos Engine — Design

Date: 2026-12-08
Status: draft, awaiting approval
Research: `reports/No ML motion capture pipeline.md` (+ notes in `research_notes/`)
Visual explainer: https://claude.ai/artifact/FCfwpj1ZbUxSTTv1xSAzzr

## 1. Intent

Chaos Engine is a standalone desktop application (C++, Vulkan) that turns human motion from **reference video clips** or **a few still images** into a compact humanoid animation file, `.chaos`.

Why:
- Hitwicket's character animation today costs megabytes of clip data, heavy Animator controllers and an animator's time. Studios without an animator cannot make animation at all.
- Anyone should be able to produce an optimized animation from a clip or a few photos.
- The owner also wants to learn C++ and graphics programming in depth while building it.

The Unity side is a **separate project** (the "Unity-Reverse-Chaos" plugin, designed later). It imports `.chaos` into a ScriptableObject and plays it with a pure-math, data-driven runtime. **Nothing in Chaos Engine depends on Unity**, and nothing Unity-specific is built here. The `.chaos` format specification is the only contract between the two.

## 2. Goals

1. Input: a video clip (static camera in v1) or a set of still images (key poses).
2. Optional input: an FBX file containing a character's skeleton rig.
3. Output: a `.chaos` file with at most 0.01 cm object-space error from the solved motion. The error target is hard; the size of about 2–3 KB per second for a ~50-bone humanoid at 30 fps is an expected result, not a limit.
4. Every stage after 2D joint detection is a deterministic algorithm: the same input and settings produce byte-identical output **on the same machine and build** (cross-platform bit-equality is not required). 2D detections are cached in the project as an input, so replaying the command log never re-runs the network.
5. A similarity solver scores how well the solved motion matches the input, and minimizes that difference with algorithms only.
6. An optional in-app "Director" agent turns short user feedback into a detailed, task-split plan of engine commands and runs it.
7. Every failure has one defined, graceful outcome. No crash on bad input.
8. Memory-efficient: stream frames through bounded buffers; never hold a whole decoded video in memory.

## 3. Non-goals

- No Unity code, Unity dependency or Unity-specific data in this engine.
- No moving-camera clips in v1 (no SLAM). They are detected and flagged as unsupported.
- No multi-person clips in v1. The user picks one subject.
- No facial animation capture in v1.
- No cloud processing. Everything except the optional Director runs offline.

## 4. Anti-goals (failure even if it "works")

- AI inside the data path: an LLM or agent that writes joint data or `.chaos` bytes.
- Output that changes between runs on the same input.
- A `.chaos` that plays wrong on a character because proportions were silently ignored.
- Shipping any component whose licence forbids commercial use (SMPL, GVHMR, Sapiens v1).
- A file format that breaks old files when a new version ships.

## 5. Constraints

- **Platform:** macOS on Apple M4 Pro first; code stays portable to Windows and Linux.
- **Toolchain on the machine:** Apple clang 21, CMake, Vulkan 1.4 via MoltenVK, glslc. FFmpeg is not installed yet.
- **AI rule:** trained vision models may run offline inside the engine (the 2D keypoint network). LLM / AI agents may only drive the workflow (Director), never produce animation data. The similarity solver uses no learned model.
- **Licences:** permissive only (MIT, BSD, Apache, zlib, MPL2). FFmpeg built LGPL-only and linked dynamically.
- **Open legal questions** (do not block building, block shipping): commercial status of COCO-trained RTMPose weights; copyright and likeness of online source clips.

## 6. Approaches considered (build order)

The finished engine is the same in all three; the order decides what works first.

| | Order | Trade-off |
|---|---|---|
| A. Format first | Codec + viewer on CMU mocap → video front end → cleanup → Director | Proves the size target first; weeks before the owner's own clip moves |
| **B. Vertical slice first (chosen)** | Clip → 2D → naive 3D → `.chaos` v0 → viewport, then deepen each stage | A working end-to-end tool early, real data through every stage, C++ and Vulkan from day one; codec chunk changes along the way |
| C. Key poses first | Images → key poses → springs → video → codec | Closest to the custom-pose goal; the best image model has no C++ path yet |

**B was approved by the owner on 2026-12-08.** The format risk of B is contained: the container (signature, chunk layout, versioning) is frozen in phase 0; only the sample codec inside `SEGM` evolves, and its version is recorded per file.

## 7. Architecture

```
 inputs            learned        algorithmic (deterministic)                      output
 ───────           ───────        ──────────────────────────────────────────       ──────
 clip.mp4 ─► Decode ─► 2D joints ─► Reject/Fill ─► Filter ─► 3D lift ─► Bone lengths
 images  ─┘           (RTMPose)                                         │
 rig.fbx ─► FBX import ─► Bone map ──────────────────────┐              ▼
                                                         ▼          Rotations
                                              Similarity solver ◄──── │
                                              (score + optimize)      ▼
                                                         │         Contacts + foot lock
                                                         ▼              │
                                                     Encoder ◄──────────┘
                                                         │
                                                     clip.chaos

 Director (optional) ─► Command system ─► drives any stage above ─► Command log (replayable)
```

### 7.1 Modules

Each module is a static library with one clear job and no knowledge of the UI.

| Module | Job | Key dependencies |
|---|---|---|
| `core` | Error type, logging, math types, arena allocator, file I/O (atomic write, mmap) | std, Eigen |
| `media` | Decode video to frames with exact timestamps; load images | FFmpeg (LGPL, dynamic), stb_image |
| `pose2d` | Person detection + 2D keypoints with confidence | ONNX Runtime + CoreML EP, RTMPose/RTMW ONNX |
| `rig` | Skeleton model, FK, FBX import, bone mapping | ufbx (MIT) |
| `solve` | Cleanup chain, 3D lift, rotations, contacts, IK, similarity solver | Eigen, Ceres |
| `keypose` | Image key poses, spring dynamics, props and events | — |
| `codec` | `.chaos` reader and writer, compression | xxHash; ACL as quality reference in tests |
| `command` | Undoable command system, command log, transactions, task scheduler | Taskflow |
| `director` | Claude API client, expand/plan/execute/verify loop | libcurl |
| `app` | Window, Vulkan viewport, Dear ImGui UI | GLFW, Vulkan 1.3, volk, VMA, vk-bootstrap, Dear ImGui, ImPlot, ImGuizmo |

Dependency direction: `app` → everything; `director` → `command`; `command` → stage modules; stage modules → `core`. No cycles. `codec` depends only on `core` so the format can be reimplemented elsewhere (Unity) from its spec alone.

### 7.2 Threading

- One decode thread pushes frames into a bounded ring buffer (back-pressure, fixed memory).
- A Taskflow pipeline runs pose inference and per-frame solving in parallel on different frames.
- The main thread owns the window, UI and Vulkan rendering.
- Vulkan draws only the viewport and UI. Vision work stays on the CPU until profiling says otherwise.

## 7.3 Canonical skeleton and conventions

- **Bones (52):** Hips, Spine, Chest, UpperChest, Neck, Head; per side Shoulder, UpperArm, LowerArm, Hand, UpperLeg, LowerLeg, Foot, Toes (22 body bones); plus 3 joints × 5 fingers per hand (30). Names follow Unity Humanoid naming so mapping is trivial, but nothing depends on Unity.
- **Fingers:** solved from RTMW hand points when the hands are visible and confident; otherwise filled from finger presets.
- **Tracks:** every bone stores a local rotation. Hips also store translation (root motion). No bone stores scale. Other bone translations are the bind pose and live in `SKEL`.
- **Conventions:** right-handed, Y up, Z forward, metres, seconds. A reader converts to its own engine's convention.
- **Scale:** with an FBX rig, from the rig. Without one, from a subject height the user enters (default 1.75 m), with bone proportions from a standard anthropometric table. Video bone lengths are then the clip median rescaled to that height.

## 7.4 Project file

A project folder holds: source references (path + content hash), cached 2D detections, the command log, rig mappings, settings, and exported `.chaos` files. Re-opening a project never re-runs inference unless the user asks.

## 8. Pipeline stages

### 8.1 Decode (`media`)
- FFmpeg with the VideoToolbox hardware decoder. Frame time = `pts × time_base` (variable frame rate safe).
- Corrupt packets become logged gaps, not failures.
- Images: each image is one frame with no timestamp; timing comes from the user.

### 8.2 2D joints (`pose2d`)
- RTMPose for body, RTMW (133 points) when hands are needed. Use the 26-point set at minimum: feet points are needed for contacts.
- Output per frame: joint x, y, confidence.
- The model sits behind one interface; it can be swapped without touching later stages.

### 8.3 Cleanup chain (`solve`), in this order
1. Reject joints with low confidence or broken bone length; fill gaps (spline for short gaps, rigid-body fill from 3 neighbours for long ones).
2. Filter: One Euro for preview; zero-lag 2nd-order Butterworth ~6 Hz for the bake (design cutoff corrected by 0.802). Per-region cutoffs; hands and feet higher.
3. 3D lift: Taylor's method (known bone lengths, scaled orthography). Each bone has a toward/away sign; signs are chosen by a shortest-path search over frames (§9.3).
4. Bone lengths: median per bone over the clip; rebuild root-to-tip.
5. Rotations: swing from bone direction, twist from a third point (limb plane, hip/shoulder line), swing-twist decomposition, per-axis joint limits. Carry the previous twist when a limb straightens.
6. Root motion: hip displacement plus planted-foot pinning.
7. Contacts: ankle/toe speed and height thresholds with hysteresis and minimum duration; user-editable.
8. Foot lock: analytic two-bone IK with pole from the tracked knee, blended at contact edges.

### 8.4 Key poses from images (`keypose`)
- Each image → 2D joints → Taylor lift → one key pose. Bone lengths come from the FBX rig if given, else from the anthropometric table scaled by subject height (a few stills are too few for a median). The user sets the time between key poses.
- In-betweens come from second-order dynamics: `k1 = ζ/(πf)`, `k2 = 1/(2πf)²`, `k3 = rζ/(2πf)`, semi-implicit Euler, k2 clamped for stability with large dt.
- Key poses carry hand and chest rotations, finger presets (grip, open, point, fist, relaxed), face presets by id, and timeline events (prop detach/attach, VFX, SFX).
- Props (e.g. a bat) follow an analytic arc with spin between detach and attach events.

## 9. FBX rig input and the similarity solver

### 9.1 FBX import (`rig`)
- Read with **ufbx** (MIT). Not the Autodesk FBX SDK (closed source, restrictive redistribution).
- Extract the bone tree, bind pose, bone lengths and joint orientations. Ignore meshes except for an optional preview.
- Reject files with no skeleton, cycles, or non-uniform scale, with a clear message.

### 9.2 Bone mapping
- DFS over the rig's hierarchy finds the root, spine chain and the four limb chains by topology.
- Names are matched against known conventions (Mixamo `mixamorig:`, 3ds Max `Bip01`, Unity-style `LeftUpperArm`, etc.).
- Where several mappings fit, the Hungarian algorithm picks the lowest-cost assignment (cost = name distance + chain position + direction in bind pose).
- The user confirms or fixes the mapping once; it is saved per rig.

### 9.3 Similarity solver
"Reinforced" here means a deterministic closed loop, not machine learning: simulate, compare, adjust, repeat.

1. **Simulate:** forward kinematics (DFS from the root) turns joint angles into joint positions, on either the capture skeleton or the user's FBX rig.
2. **Project:** joints go through the estimated camera into 2D.
3. **Compare:** score against the detected 2D joints, weighted by confidence.
4. **Adjust:** Levenberg-Marquardt (Ceres) changes joint angles to lower the error, subject to joint limits and a temporal smoothness term.
5. **Repeat** until the improvement is below a threshold or an iteration cap is hit. Fixed caps and fixed ordering keep it deterministic.

Supporting algorithms:
- **Depth-sign choice:** per frame, each candidate pose is a node; the cost between frames is joint-velocity change plus joint-limit violation. The shortest path through all frames (Viterbi / Dijkstra on a layered graph) picks the sign set. Candidates are pruned (beam) so the 2ⁿ explosion never happens.
- **Time alignment:** dynamic time warping is used only where timing is not frame-locked: key-pose sequences scored against a reference clip, and comparing two takes. A video solve is frame-locked and skips it.
- **Scope of one solve:** Levenberg-Marquardt runs over a sliding window of 30 frames with 10 frames overlap, so memory stays bounded; windows run in order, frames inside a window in parallel.
- **Camera:** weak perspective for the Taylor lift; for reprojection scoring, a pinhole camera with focal length from file metadata if present, else from an assumed 60° horizontal field of view, then refined once per clip by the solver.

Similarity measures (each shown in the UI):
- Joint angle difference: quaternion geodesic angle.
- Bone direction match: cosine similarity.
- Position error after Procrustes alignment (removes scale and offset).
- 2D reprojection error in pixels.
- Foot-contact agreement.

Two comparison modes:
- **Input vs solved capture skeleton:** how well the solve matches the video.
- **Input vs solved user rig:** how well the motion survives on the user's character. Uses only proportion-independent measures (angles, directions, contacts, end-effector positions normalized by limb length), because absolute positions cannot match when proportions differ.

Auto-tuning: a deterministic search (coordinate descent over a fixed grid) over filter and solver settings, keeping the best-scoring set. No trained model.

UI: a per-frame score timeline, coloured good to bad, so weak frames stand out for correction.

## 10. `.chaos` file format (`codec`)

### 10.1 Container
- Signature: `89 43 48 41 4F 53 0D 0A` (`\x89CHAOS\r\n`).
- Header: format version (u16 major, u16 minor), flags.
- Chunks: `length u32 | type 4 chars | flags u32 | reserved u32 | payload (16-byte aligned, zero-padded) | xxHash64 u64 | reserved u64`. Exact bytes: `docs/format/chaos-container.md`.
- Little-endian throughout. Payloads 16-byte aligned and padded so a decoder can read u64 words without bounds checks.
- Chunk flag bit 0 marks critical vs ancillary (all chunk names are upper case, so name case cannot carry it): unknown ancillary chunks are skipped; unknown critical chunks fail loudly. A chunk type may appear at most once. Every file ends with an empty critical `END ` chunk, so a file cut between chunks is detected.
- Writer writes to a temp file and renames atomically.
- Reader validates every offset and length against file size, and every hash, before use.

### 10.2 Chunks
| Chunk | Critical | Contents |
|---|---|---|
| `END ` | yes | Empty end marker; must be last |
| `SKEL` | yes | Canonical capture skeleton: bone-name hashes, parents, bind pose |
| `TRAK` | yes | Track classes (default / constant / animated) and constant values |
| `SEGM` | yes | Codec version, per-segment bit-rate tables, ranges, packed samples |
| `CNTC` | no | Per-frame foot and hand contact bits |
| `EVNT` | no | Timeline events (prop attach/detach, VFX, SFX ids) |
| `META` | no | Source timebase and per-frame pts, tool version, settings hash |
| `RIGS` | no | **Option C:** the user's FBX rig (bone names, parents, bind pose) and the same motion re-solved in that rig's bone space, plus the bone map to the canonical skeleton |

A reader that ignores `RIGS` gets canonical, reusable motion. A reader that understands `RIGS` gets motion exact for that one character.

### 10.3 Codec (inside `SEGM`)
- Uniform sampling at the bake rate.
- Classify tracks; drop default and constant tracks into `TRAK`.
- Segments of ~16 samples, range-reduced per segment.
- Variable bit rate per track per segment (0, 3–16, 23 bits), chosen greedily leaves-to-root against object-space virtual-vertex error ≤ 0.01 cm.
- v0 (phase 1) stores raw float samples; the real codec lands in phase 3 with a new codec version number. ACL is used in tests as the size and error reference.
- Version policy: v0 is development-only; files from it are re-baked from their projects, not supported by readers. From codec v1 on, every reader decodes every released codec version.
- Layout keeps per-segment random access, so a reader can either decode at import or sample at play time; the Unity plugin chooses later.

## 11. Command system and Director

### 11.1 Command system (`command`)
- Every change, from UI or Director, is a command: name, typed parameters, declared footprint (joints × frame range), do, undo.
- Commands append to the project's command log. Replaying the log on the same input rebuilds the same output.
- A **transaction** groups commands; if any fails, all roll back.
- The scheduler runs commands whose footprints do not overlap in parallel; overlapping ones run in order.

### 11.2 Director (`director`)
- Optional chat panel. Off by default; the engine is fully usable without it.
- Stages: **Expand** (short prompt → measurable spec) → **Plan** (task graph as validated JSON: tasks, commands, dependencies, footprints) → user **approves**, edits or auto-runs → **Execute** as one transaction → **Verify** (render preview frames, compare to spec) → **Report**, or propose a follow-up plan. No silent retries.
- The agent sees a text summary of project state, similarity scores and preview frames on request.
- The agent can only call engine commands. It never writes joint data or file bytes.
- Model: Claude Opus 5.5 (`claude-opus-5-5`), adaptive thinking, structured outputs for the plan. Called over HTTPS with libcurl (no official C++ SDK); the app runs its own tool loop.
- Credentials: `ant auth login` on the machine, or an API key. Never stored in the project or log.
- The Director is the only networked component.

### 11.3 Analysis assist (optional, minimal AI)
- The engine first solves every frame algorithmically. Weak landmarks fall back down fixed tiers (heel → ankle → knee; head → nose → neck) using body proportions, so a hidden heel or a lowered face never drops a frame. Inferred joints are marked (confidence < 0.5, drawn amber).
- After analysis the engine lists **issue spans** it found on its own: frame ranges where a landmark stayed inferred for long, the subject was lost, confidence dropped, or left/right likely swapped.
- The user sees the list and is asked whether to enhance those spans with AI. Off by default; declining changes nothing.
- On yes, each issue type has its own **pre-baked prompt**, versioned in the repo. The engine fills it with only that span's compact numeric summary (joint ids, frame range, scores, neighbouring poses) and, only when the issue type needs it, one or two small cropped frames.
- One request per span, single turn, structured output, no tool loop, no thinking, small `max_tokens`. Smallest model that passes the issue-type eval (start with Claude Haiku 5.5, `claude-haiku-5-5`).
- The answer is engine commands only (for example "use the neck tier for the head in frames 40–55", "swap left/right in frames 12–18"). The algorithm then re-solves those frames. Same AI rule as the Director: the agent never writes joint data. Every hint is an undoable command in the log.
- Token and cost estimate is shown before sending; the user can approve per span or all at once.

## 12. Error handling

All module boundaries return `std::expected<T, chaos::Error>`. No exceptions cross a module boundary.

| Failure | Outcome |
|---|---|
| Unsupported or unreadable file | Error shown before any processing |
| Corrupt video packet | Logged gap, filled later, processing continues |
| No person / several people | Stop and ask the user to pick the subject |
| Panning camera detected | Flag unsupported (v1); no silent bad output |
| Low-confidence joints | Masked, filled, marked on the score timeline |
| FBX with no skeleton or bad scale | Clear error naming the problem |
| Bone map ambiguous | Ask the user to confirm |
| Solver fails to converge | Keep best result so far; mark frames red |
| Model file or GPU driver missing | CPU fallback with warning |
| Out of disk / crash during save | Temp file + atomic rename; old file intact |
| Corrupt `.chaos` | Rejected on hash or bounds check, never partially used |
| Director offline, refused, or plan task fails | Engine unaffected; plan rolls back as one undo |

## 13. Testing

- Unit tests per module (GoogleTest or Catch2).
- Golden files: writer output compared byte-for-byte; determinism test runs the pipeline twice and compares.
- Fuzzing: libFuzzer (Homebrew LLVM) on the `.chaos` reader and the FBX importer, seeded with goldens.
- Reference data: CMU mocap clips for codec size and error targets.
- Evaluation set: own short clips of game motions (landing, throw, catch, jump, crouch) with similarity scores tracked over time.
- Sanitizers (ASan, UBSan) on in debug builds.

## 14. Left to the builder

- Exact ONNX model variant and input size, after benchmarking on the M4 Pro.
- Test framework choice (GoogleTest vs Catch2).
- Solver weights and thresholds, tuned on the evaluation set.
- UI layout details.
- Whether to bundle KosmicKrisp alongside MoltenVK in phase 0 or phase 6.

## 15. Phases (v1 = phases 0–6)

| Phase | Delivers | Done when |
|---|---|---|
| 0 Foundations | CMake/vcpkg, `core`, command system, frozen container, test + fuzz harness, Vulkan + ImGui window | App opens on MoltenVK; tests pass |
| 1 Vertical slice | Decode, RTMPose, naive lift, `.chaos` v0, viewport playback, project file | A 10 s static clip plays as a skeleton and round-trips |
| 2 3D and cleanup | Full cleanup chain, Taylor lift with shortest-path signs, rotations, contacts, foot lock | Feet planted; stable angles on the evaluation set |
| 3 Codec | Codec v1, ACL comparison, reader fuzzing | 0.01 cm met on CMU and own clips |
| 4 Rig and similarity | FBX import, bone mapping, similarity solver, score timeline, auto-tune, `RIGS` | Own FBX rig plays the solved clip; scores shown |
| 5 Editor and key poses | Timeline, KLT-assisted correction, key poses, springs, props, events | Five-pose entry sequence built from images |
| 6 Director and hardening | Director agent, driver bundling, LGPL compliance, perf pass, licence review | Plain-language edit works and rolls back; release build on a clean Mac |

## 16. Calls I made (owner to check)

- Build order B (vertical slice), since no order was picked.
- ufbx over the Autodesk FBX SDK.
- `RIGS` as one ancillary chunk for option C.
- Static-camera, single-person scope for v1.
- Director off by default; plan approval on by default.
- Raw float `SEGM` in v0, real codec in phase 3.
- 52-bone canonical skeleton, Unity Humanoid naming, right-handed Y-up metres.
- Determinism per machine and build only; 2D detections cached as project input.
- Scale from rig, else user-entered height (default 1.75 m).
- Solver over 30-frame sliding windows; DTW only for non-frame-locked comparisons.
- Codec v0 not supported after phase 3; every later version supported forever.
