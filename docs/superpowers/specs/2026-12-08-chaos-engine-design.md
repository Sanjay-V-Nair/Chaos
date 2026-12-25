# Chaos Engine — Design

Date: 2026-12-08
Status: approved 2026-12-08; amended 2026-12-11 (learned 3D body, phase 2b; turned-frame detection, visible-only bodies, drawn subject boxes)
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

1. Input: a video clip or a set of still images (key poses). Film-style clips work: camera cuts, a moving camera, unusual poses (inverted, airborne), several people, motion blur and partial occlusion. A static camera still gives the best root motion.
2. Optional input: an FBX file containing a character's skeleton rig.
3. Output: a `.chaos` file with at most 0.01 cm object-space error from the solved motion. The error target is hard; the size of about 2–3 KB per second for a ~50-bone humanoid at 30 fps is an expected result, not a limit.
4. Every stage after the learned vision stage (detection, 2D joints, per-frame 3D body) is a deterministic algorithm: the same input and settings produce byte-identical output **on the same machine and build** (cross-platform bit-equality is not required). All network outputs are cached in the project as an input, so replaying the command log never re-runs a network.
5. A similarity solver scores how well the solved motion matches the input, and minimizes that difference with algorithms only.
6. An optional in-app "Director" agent turns short user feedback into a detailed, task-split plan of engine commands and runs it.
7. Every failure has one defined, graceful outcome. No crash on bad input.
8. Memory-efficient: stream frames through bounded buffers; never hold a whole decoded video in memory.

## 3. Non-goals

- No Unity code, Unity dependency or Unity-specific data in this engine.
- No camera solving (SLAM) in v1. With a moving camera the body pose is correct, but root motion is relative to the camera and is flagged as approximate.
- One subject per solve. With several people the user picks one; the tracker follows it.
- No facial animation capture in v1.
- No cloud processing. Everything except the optional Director runs offline.

## 4. Anti-goals (failure even if it "works")

- AI inside the data path: an LLM or agent that writes joint data or `.chaos` bytes.
- Output that changes between runs on the same input.
- A `.chaos` that plays wrong on a character because proportions were silently ignored.
- Shipping commercially with a component whose licence forbids it. The learned 3D body model (SAM 3D Body, SAM Licence) is accepted for non-commercial use; the owner decided on 2026-12-11 not to commercialise for now. Re-check before any commercial release.
- A file format that breaks old files when a new version ships.

## 5. Constraints

- **Platform:** macOS on Apple M4 Pro first; code stays portable to Windows and Linux.
- **Toolchain on the machine:** Apple clang 21, CMake, Vulkan 1.4 via MoltenVK, glslc. FFmpeg is not installed yet.
- **AI rule (changed 2026-12-11):** trained vision models may run offline inside the engine: the person detector, the 2D keypoint network and the per-frame 3D body network (SAM 3D Body). Their outputs are cached measurements. Everything after them (cleanup, temporal filtering, bone lengths, rotations, contacts, foot lock, codec) stays deterministic code. LLM / AI agents may only drive the workflow (Director), never produce animation data. No agent is required to run the engine. The similarity solver uses no learned model.
- **Licences:** code dependencies permissive only (MIT, BSD, Apache, zlib, MPL2). FFmpeg built LGPL-only and linked dynamically. Model weights: SAM 3D Body under the SAM Licence, non-commercial use accepted by the owner (see §4).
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
 inputs            learned (offline, cached)          algorithmic (deterministic)                       output
 ───────           ─────────────────────────          ─────────────────────────────────────────         ──────
 clip.mp4 ─► Decode ─► Shot cuts ─► Person boxes ─► 3D body per frame ─► Track subject ─► Fill/Filter per shot
 images  ─┘           (algorithmic)  (YOLOX)        (SAM 3D Body; RTMPose        │
                                                     2D kept for scoring)         ▼
 rig.fbx ─► FBX import ─► Bone map ──────────────────────┐                Bone lengths ─► Rotations
                                                         ▼                                    │
                                              Similarity solver ◄─────────────────────────────┤
                                              (score + optimize)                              ▼
                                                         │                         Contacts + foot lock
                                                         ▼                                    │
                                                     Encoder ◄────────────────────────────────┘
                                                         │
                                                     clip.chaos

 Director (optional) ─► Command system ─► drives any stage above ─► Command log (replayable)
```

The learned 3D body network replaced the Taylor lift on 2026-12-11 (phase 2b). Reason: the geometric lift needs a static, level camera and an upright subject; real reference clips (film shots with cuts, low angles, an inverted subject, blur and occluders) broke it. The network gives a camera-space 3D pose per frame; the deterministic chain after it turns those noisy per-frame poses into clean, temporally stable, game-ready rotations.

### 7.1 Modules

Each module is a static library with one clear job and no knowledge of the UI.

| Module | Job | Key dependencies |
|---|---|---|
| `core` | Error type, logging, math types, arena allocator, file I/O (atomic write, mmap) | std, Eigen |
| `media` | Decode video to frames with exact timestamps; load images | FFmpeg (LGPL, dynamic), stb_image |
| `pose2d` | Person detection + 2D keypoints with confidence | ONNX Runtime + CoreML EP, RTMPose/RTMW ONNX |
| `body3d` | Per-frame 3D body (SAM 3D Body): crop, backbone + decoder (ONNX), MHR + camera heads, MHR skeleton FK and skinning to 70 keypoints in camera space | ONNX Runtime, SAM 3D Body ONNX export |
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

A project folder holds: source references (path + content hash), cached network outputs (boxes, 2D joints, 3D body, shot cuts), the command log, rig mappings, settings, and exported `.chaos` files. Re-opening a project never re-runs inference unless the user asks.

## 8. Pipeline stages

### 8.1 Decode (`media`)
- FFmpeg with the VideoToolbox hardware decoder. Frame time = `pts × time_base` (variable frame rate safe).
- Corrupt packets become logged gaps, not failures.
- Images: each image is one frame with no timestamp; timing comes from the user.

### 8.2 Shot cuts (`media`)
- Per decoded frame, a 64-bin luma histogram. A cut is a frame whose histogram distance to the previous frame is far above the clip's median distance (fixed ratio and floor). Cuts are cached with the detections.
- Each shot is solved as its own segment: filters, continuity guards and contacts never cross a cut. Root position restarts at the cut; orientation stays continuous through the subject's own heading.

### 8.3 Vision (`pose2d`, `body3d`), learned
- Two analysis modes. **Analyse** (default, for clear upright clips): one detector pass; SAM 3D Body on boxes scoring ≥ 0.5. **Deep analysis** (a separate button, `--deep 1`): the turned pass below plus SAM 3D Body on every box; roughly twice as slow.
- YOLOX person boxes, every person, every frame. Deep analysis runs the detector twice per frame, on the image and on the image turned 180°; a turned-pass person whose head is below the hips is mapped back and merged (IoU > 0.5 with an upright box keeps the higher score). Reason: detectors trained on upright people miss hanging and flipping performers.
- Drawn subject boxes: the user can draw the subject's box on one or more frames in the Video view (`add_subject_box`). Boxes are linearly interpolated between keys; 2D keypoints and SAM 3D Body run on each interpolated box and the result becomes the subject (box score 2.0, first in its frame). This covers performers the detector never finds (cropped heads, dark armour).
- Adaptive 3D sampling (both modes). Detection and 2D keypoints run on every frame; SAM 3D Body, the expensive step, runs on bundles. A bundle is the next `s` frames after the last 3D keyframe. If the same people are in every frame of it and each middle frame's 2D joints lie within 2% of body height of the straight line between the bundle ends, 3D runs on the last frame only and the middle frames are interpolated; the step then doubles (1, 2, 4, 8). Otherwise the bundle falls back to 3D on every frame and the step restarts at 1. Source: adaptive step-size control from ODE solvers (grow on accepted steps, shrink on rejected ones) combined with sparse-frame pose interpolation (DeciWatch, K-FPN); the 8-frame cap follows keyframe-gap limits in SLAM keyframe selection.
- SAM 3D Body per box (all boxes in deep analysis, since weak boxes were often the performer; boxes ≥ 0.5 otherwise): 512×512 crop (1.25 padding, fixed 0.75 aspect), DINOv3 backbone + promptable decoder (ONNX), MHR and camera heads, MHR skeleton FK + skinning to the 70 MHR keypoints, in camera space (x right, y down, z away, metres) with the predicted camera translation. Focal length from file metadata, else the image diagonal.
- RTMPose Halpe-26 2D stays for the 2D score timeline and reprojection checks.
- Output per person per frame: 70 keypoints in 3D + 2D, box, scores. Everything is cached in the project (`detections.bin`); replay never re-runs a network.
- The models sit behind one interface each; either can be swapped without touching later stages.

### 8.3.1 Visible-only bodies (default) and full body (opt-in)
- Default (`set_full_body 0`): a bone moves only while its joint and its child's joint are seen in the image (2D score ≥ 0.3, short runs under 1/4 s ignored). Elsewhere it blends to the rest pose over 3 frames with confidence 0. A foot plants only while its ankle and toes are seen; user "Plant" overrides still apply. Clips framed from the waist up give an upper-body animation, not guessed legs.
- Full body (`set_full_body 1`): unseen parts keep the network's guess, for full-body humanoid retargets.
- The baked file records `body=visible|full` in its meta.
- Warning: when the subject's box centre moves less than a quarter of its height over the clip (image space: depth noise moves a statue's 3D root by metres) while other people are present, the app warns that the pick is probably a bystander.

### 8.4 Cleanup chain (`solve`), in this order
1. Track the subject across frames (box overlap + 3D pose distance); the user picks when ambiguous.
2. Map the 70 MHR keypoints to the canonical joints (Halpe-26 layout: neck, hip centre and head top derived).
3. Camera to world: x right, y up, z toward the camera; up is the camera's up unless a floor plane is found from planted feet, which then defines up.
4. Reject outliers (bone-length jump, per-frame 3D speed above a body-part limit); fill gaps (spline for short gaps, carry for long ones); resample to a uniform rate. Per shot.
5. Filter: zero-lag 2nd-order Butterworth ~6 Hz on 3D positions (design cutoff corrected by 0.802). Hands and feet higher. Per shot.
6. Bone lengths: median per bone over the clip, rescaled to the subject height; rebuild root-to-tip.
7. Rotations: swing from bone direction, twist from a third point (limb plane, hip/shoulder line), swing-twist decomposition, per-axis joint limits. Carry the previous twist when a limb straightens.
7a. Hold still bones: where a bone only sways (a run of at least 1/3 s, per shot, staying within 4° / confidence of its mean pose, with its two halves less than half that apart so a slow sweep is kept), hold it on the mean pose, blended over 3 frames. Removes hand sway and the wobble of poorly seen limbs. The 4° is a per-project setting (`set_hold_deg`, 0–20°, 0 = off), recorded as `hold_deg=` in the clip meta.
8. Root motion: hip displacement plus planted-foot pinning.
9. Contacts: ankle/toe speed and height thresholds with hysteresis and minimum duration; user-editable.
10. Foot lock: analytic two-bone IK with pole from the tracked knee, blended at contact edges.
11. Refine (optional, `set_refine`, recorded as `refine=0|1` in the clip meta): moves each shot onto the 2D joints, see §9.3. Hold still is not repeated after it. Then unseen bones rest.

### 8.4 Key poses from images (`keypose`)
- Each image → SAM 3D Body → one key pose. Bone lengths come from the FBX rig if given, else from the anthropometric table scaled by subject height (a few stills are too few for a median). The user sets the time between key poses.
- In-betweens come from second-order dynamics: `k1 = ζ/(πf)`, `k2 = 1/(2πf)²`, `k3 = rζ/(2πf)`, semi-implicit Euler, k2 clamped for stability with large dt.
- Key poses carry hand and chest rotations, finger presets (grip, open, point, fist, relaxed), face presets by id, and timeline events (prop detach/attach, VFX, SFX).
- Props (e.g. a bat) follow an analytic arc with spin between detach and attach events.

## 9. FBX rig input and the similarity solver

### 9.1 FBX import (`rig`)
- Read with **ufbx** (MIT). Not the Autodesk FBX SDK (closed source, restrictive redistribution).
- Extract the bone tree, bind pose, bone lengths and joint orientations. Meshes are read only for the viewport preview (phase 4b): skinned on the CPU, lit, with base-colour textures found by file name under the FBX folder; texture and colour overrides are commands. See `2026-12-15-chaos-phase-4b-rig-view-design.md`.
- Reject files with no skeleton, cycles, or non-uniform scale, with a clear message.

### 9.2 Bone mapping
- DFS over the rig's hierarchy finds the root, spine chain and the four limb chains by topology.
- Names are matched against known conventions (Mixamo `mixamorig:`, 3ds Max `Bip01`, Unity-style `LeftUpperArm`, etc.).
- Where several mappings fit, the Hungarian algorithm picks the lowest-cost assignment (cost = name distance + chain position + direction in bind pose).
- The user confirms or fixes the mapping once; it is saved per rig.

### 9.3 Similarity solver (built in phase 4c, 2026-12-25)
A deterministic closed loop, not machine learning: simulate, compare, adjust, repeat. Details, trial and reasons: `2026-12-25-chaos-phase-4c-similarity-design.md`.

**Refine** (`set_refine`, off by default) runs per camera shot after foot lock:
1. **Simulate:** forward kinematics of the capture skeleton.
2. **Project:** a pinhole camera whose focal length and centre are fitted once per clip from the cached 2D and 3D keypoints (the network's own camera is not cached), and one camera offset per frame.
3. **Compare:** 2D distance to the detected joints, weighted by score, with a Cauchy loss against outliers.
4. **Adjust:** Levenberg-Marquardt (Ceres, one thread, at most 30 iterations) changes joint angles and the root, with a pull toward the current pose, smoothness of the change, and planted ankles held. Joint limits and foot lock follow.
5. **Keep or reject** per shot: kept only when the median 2D error falls, jitter p95 rises by at most 10% (or 0.1°), foot skate by at most 0.2 cm, and flips do not rise. A rejected or failed shot keeps its unrefined pose; it is never an error.

A shot over 300 frames is solved in pieces of 300 that overlap by 30 and are blended, which bounds memory (about 400 MB per piece).

With Refine on, a bake runs on the worker thread. The old clip stays visible but counts as out of date, and cannot be exported, until the bake ends. Cancel keeps the edit and offers Bake again. Rig and material edits never solve again.

**Scores** per frame, 0–100, drawn as two strips under the time slider (red to green, number on hover, click to seek):
- **Video match** = 100 × (1 − mean 2D joint distance in % of the box side / 8).
- **Rig match** = the lower of 100 × (1 − limb direction difference in the image / 30°) and 100 × (1 − planted-foot slide / 10 cm at the subject's scale). Independent of proportions.
- Frames without the subject have no score and are grey.

**Auto-tune** tries Hold still at 0, 2, 4, 6, 8, 10, 14 and 20 degrees and the user's value. Lowest cost wins: median 2D error % + 0.5 × jitter p95 (deg) + 0.5 × foot skate (cm) + flips. A tie keeps the user's value. The result is one `set_hold_deg` command.

**Time alignment:** dynamic time warping is needed only where timing is not frame-locked (key-pose sequences, comparing two takes), so it moves to phase 5.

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
| `CONF` | no | Per-frame, per-bone confidence, one byte each (added in phase 3) |
| `EVNT` | no | Timeline events (prop attach/detach, VFX, SFX ids) |
| `META` | no | Source timebase and per-frame pts, tool version, settings hash |
| `RIGS` | no | **Option C:** the user's FBX rig (bone names, parents, bind pose) and the same motion re-solved in that rig's bone space, plus the bone map to the canonical skeleton. Stored as the bone map plus a complete inner v1 file of the rig clip (phase 4a) |

A reader that ignores `RIGS` gets canonical, reusable motion. A reader that understands `RIGS` gets motion exact for that one character.

### 10.3 Codec (inside `SEGM`)
- Uniform sampling at the bake rate.
- Classify tracks; drop default and constant tracks into `TRAK`.
- Segments of ~16 samples, range-reduced per segment.
- Variable bit rate per track per segment (0, 3–16, 23 bits), chosen greedily leaves-to-root against object-space virtual-vertex error ≤ 0.01 cm.
- v0 (phase 1) stores raw float samples; the real codec lands in phase 3 with a new codec version number. ACL is used in tests as the size and error reference.
- Codec v1 (phase 3) settings: error bound 0.01 cm at virtual vertices 3 cm along each bone's axes (ACL's defaults, in metres). Rotations stored as x, y, z with w ≥ 0. A track is constant or default when holding it moves its farthest descendant vertex by at most a tenth of the bound. Segment ranges are 8-bit fractions of the clip range; rate 0 keeps one 16-bit value per segment; rate 23 uses the clip range. The greedy pass repeats until no bone needs a bump, and the encoder decodes its own output: any segment still over the bound gets its failing chains at 23 bits. Byte layout: `docs/format/chaos-container.md`, "v1 payloads".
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
| No person / several people | Stop and ask the user to pick the subject: click a box in the Video view on any frame, or draw one |
| Moving camera detected | Body pose solved; root motion flagged approximate |
| Camera cut | Shots solved as separate segments |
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
| 2b Learned 3D | Shot cuts, SAM 3D Body per frame (`body3d`), detections cache v2, 3D cleanup chain; Taylor lift removed | BlackWidowTrim.mov and test.mp4: no flips, feet planted, upright landing pose |
| 3 Codec | Codec v1, ACL comparison, reader fuzzing | 0.01 cm met on CMU and own clips |
| 4a Rig | FBX import, bone mapping, retarget, `RIGS` | Own FBX rig plays the solved clip |
| 4b Rig view | Skinned mesh with materials and textures in the viewport, Materials window, Unreal-style default layout | Own FBX rig shows its textured mesh moving with the clip |
| 4c Similarity | Refine (Ceres, keep-or-reject), video and rig scores on a timeline, auto-tune of Hold still | Scores shown on the rig's clip |
| 5 Editor and key poses | Timeline, KLT-assisted correction, key poses, springs, props, events | Five-pose entry sequence built from images |
| 6 Director and hardening | Director agent, driver bundling, LGPL compliance, perf pass, licence review | Plain-language edit works and rolls back; release build on a clean Mac |

## 16. Calls I made (owner to check)

- Build order B (vertical slice), since no order was picked.
- ufbx over the Autodesk FBX SDK.
- `RIGS` as one ancillary chunk for option C.
- Single-subject solves; moving camera solves body pose with approximate root motion (changed 2026-12-11).
- Learned per-frame 3D body (SAM 3D Body) replaces the Taylor lift (owner decision 2026-12-11).
- Director off by default; plan approval on by default.
- Raw float `SEGM` in v0, real codec in phase 3.
- 52-bone canonical skeleton, Unity Humanoid naming, right-handed Y-up metres.
- Determinism per machine and build only; all network outputs cached as project input.
- Scale from rig, else user-entered height (default 1.75 m).
- Solver over whole shots, in pieces of 300 frames (30-frame windows until 2026-12-25); DTW only for non-frame-locked comparisons, moved to phase 5.
- Codec v0 not supported after phase 3; every later version supported forever.
- Codec v1: ACL's default error settings; confidence moved to an ancillary `CONF` chunk as u8; frames × bones ≤ 2^24 per clip (made in phase 3).
