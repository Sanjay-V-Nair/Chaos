# Chaos Engine: project status

Last updated: 2026-12-25. Phase 4c is on local branch `phase4c-similarity`; local `main` is ahead of `origin/main`. Neither is pushed.

This file is the hand-off summary: what is built, what was learned, what is still wrong. The binding design is
`docs/superpowers/specs/2026-12-08-chaos-engine-design.md` (§15 lists the phases); the long-form explainer is
`reports/chaos-engine-blueprint.html`. Per-phase plans are in `docs/superpowers/plans/`.

## What the project is

A C++23 / Vulkan (MoltenVK) desktop app for macOS that turns a video (or stills) into a compact `.chaos`
humanoid animation file. Learned vision models measure the body; everything after them is deterministic code.

Pipeline: decode (FFmpeg) → person boxes (YOLOX, HumanArt) → 2D joints (RTMPose Halpe-26) → 3D body per box
(SAM 3D Body, 70 MHR keypoints, camera space) → detections cache → subject tracking → per-shot learned lift
(reject, fill, place, resample, Butterworth, scale) → rotations → contacts → foot lock → `.chaos` clip v0.

## Build, run, test

- Build: `cmake --preset debug && cmake --build --preset debug` (release: `--preset release`).
- Tests: `ctest --preset debug`. Run them **serially**: `-j8` makes macOS lose the Metal compiler service
  (`Unable to reach MTLCompilerService`) and model tests fail.
- App: `build/release/src/app/chaos_app` (window). CLI:
  - `chaos_app --eval <video> <project_dir> [--height m] [--deep 1]` prints frames, skate, flips, jitter p95, shots, camera_moving, then video_match, err_pct and, with a rig, rig_match.
  - `chaos_app --bake <video> <project_dir> <out.chaos> [--subject i] [--height m] [--full-body 0|1] [--hold-deg 0..20] [--refine 0|1] [--deep 1] [--box f,x1,y1,x2,y2]... [--rig file.fbx]`
- Models download at configure time into `.models/` (git-ignored; SAM 3D Body is about 3 GB).
- Sample clips: `SampleTests/test.mp4` (clean, the reference "good" clip), `SampleTests/BlackWidowTrim.mov`
  (inverted landing, hard), `SampleTests/test.mov` (Iron Man hover, flip, landing; hard).

## Phases

| Phase | Status | Delivered |
|---|---|---|
| 0 Foundations | Done | CMake, `core`, command system with undo and replayable log, frozen container format, tests + fuzz harness, Vulkan + ImGui window |
| 1 Vertical slice | Done | Video decode, RTMPose 2D, naive lift, `.chaos` v0, viewport playback, project file, detections cache |
| 2 3D and cleanup | Done, then superseded in part | Full cleanup chain, Taylor lift, rotations, contacts, foot lock. Taylor lift failed on film clips and was removed in 2b |
| 2b Learned 3D | Built; gate **not met** | Shot cuts, SAM 3D Body per box, cache with 3D, per-shot cleanup. Gate: BlackWidow no flips, feet planted, upright landing |
| 2b follow-ups | Done (2026-12-11) | See "Since phase 2b" below |
| 3 Codec | Done (2026-12-11, branch `phase3-codec`) | Codec v1, ACL comparison, reader fuzzing. Gate met: 0.01 cm on 5 CMU and 4 own clips, 1.00–1.03× ACL size on CMU |
| 4a Rig | Built (2026-12-11, branch `phase4a-rig`); in-app check pending | FBX import (ufbx), bone mapping with fixes as commands, retarget, `RIGS` chunk, `--rig`, Rig panel. Gate rig `Main_Rig.fbx` (AdvancedSkeleton, 77 bones): 22/22 mapped, flagged for review (upper arms matched by shape); needed the parent/child swap fix |
| 4b Rig view | Built (2026-12-15), merged to local `main` 2026-12-25; look not yet confirmed by the owner | Skinned textured mesh in the viewport (CPU skinning, ImageIO textures found by file name under the FBX folder), Materials window with `set_material_texture` / `set_material_color`, Mesh toggle, Unreal-style default layout with Window → Reset layout, layout saved per user, per-run event log with crash backtraces in `~/Library/Logs/Chaos Engine/`. `Main_Rig.fbx`: 11 meshes, 74,841 triangle corners, 10 materials, 4 of 6 textures found (wristband and normal map missing) |
| 4c Similarity | Built (2026-12-25, branch `phase4c-similarity`); not yet seen in the app by the owner | Refine (Ceres 2.2.0, Eigen 3.4.0) with keep-or-reject, on the worker thread with cancel and Bake again; Video match and Rig match strips; Auto-tune of Hold still; `--refine`, scores in `--eval` |
| 5 Editor and key poses | Not started | Timeline, KLT-assisted correction, key poses, springs, props, events |
| 6 Director and hardening | Not started | Director agent, bundling, LGPL compliance, perf, licence review |

## Since phase 2b (all committed)

- **Turned-frame detection.** Detectors trained on upright people miss hanging or flipping people. Deep analysis
  also detects on the frame turned 180°; only head-below-hips finds are merged (the turned pass also re-finds
  upright people as partial duplicates).
- **Fast vs deep analysis.** Analyse: one detector pass, 3D on boxes scoring ≥ 0.5. Deep analysis (button,
  `--deep 1`): turned pass plus 3D on every box.
- **Adaptive 3D bundling** (both modes). SAM 3D Body runs on bundles of 1, 2, 4, 8 frames while every middle
  frame's 2D joints stay within 2% of body height of the line between the bundle ends; the middle is
  interpolated. A failed bundle falls back to every frame and the step restarts at 1. Based on ODE adaptive
  step control plus sparse-frame pose interpolation (DeciWatch, K-FPN). test.mp4: 382 s → 214 s, 3D on 192 of
  303 frames, same quality.
- **Visible-only bodies** (default). A bone moves only while its joint and child joint are seen (2D score ≥ 0.3);
  otherwise it rests with confidence 0. Feet plant only when seen. `set_full_body 1` keeps the network's guess.
  Clip meta records `body=visible|full`.
- **Draw-a-box subject.** Video panel with a frame slider: click a detection to pick the subject on any frame,
  drag to draw the subject's box, "Track boxes" interpolates boxes between keys and runs 2D + 3D inside them.
- **Hold still bones** (solve, after rotations). A bone that only sways for at least 1/3 s is held on its mean
  pose: allowed sway 4° at confidence 1, wider when poorly seen (up to 16°); a slow sweep (halves differ by
  more than half the limit) is kept as motion. Override per project: "Hold still (deg)" slider,
  `set_hold_deg 0..20` (0 = off), `--hold-deg`; clip meta records `hold_deg=`. Fixes hand sway and the poorly seen right-leg wobble on
  Landing.mp4.
- **Still-subject warning** when the subject's box barely moves while other people are present (a statue or
  crew member was picked).

## Phase 4c: scores, Refine, auto-tune (2026-12-25)

Release build, on copies of the owner's projects with `Main_Rig.fbx`. Repeat bakes are byte-identical.

| Clip | Refine | Video match | 2D error (% of box) | Rig match | Jitter p95 | Solve and score |
|---|---|---|---|---|---|---|
| Landing.mp4 (51 frames, hold 4°) | off | 46 | 4.6 | 74 | 2.08° | |
| | on, kept | 79 | 1.6 | 80 | 2.21° | 2 s |
| test.mp4 (303 frames, hold 0°) | off | 81 | 1.6 | 88 | 2.13° | |
| | on, kept | 88 | 1.0 | 91 | 2.15° | 7 s, 416 MB peak |

- 2D error here is the `err_pct` of `--eval`: the median frame's mean. Refine and Auto-tune judge by the median over all
  joints, which is lower: Landing 3.76 → 1.12.
- Refine also turns the upper chest, neck and head (median 11° on Landing), which have no scored 2D joint.
- Auto-tune moves little: over the whole Hold still range the 2D error changes by about 0.2 points. With Refine on it
  picked 10° for Landing. The cost does not see that a held bone looks stiff.
- **Not tested on real video:** clips with cuts, a moving camera, or a shot over 300 frames (synthetic
  tests, and variants cut, panned and lengthened from the cached analysis of test.mp4).
- Ceres and Eigen are built with the app (about 100 s once) and optimised even in the debug build.

## File dialogs (2026-12-25)

Every path field (project folder, video, rig FBX, texture, `.chaos` file) has a "..." button that opens the macOS open
dialog, limited to matching files (`src/app/file_dialog.mm`). It only fills the field; the panel's own button still acts.

## Evaluation results (latest)

| Clip | Result | Notes |
|---|---|---|
| test.mp4 | flips 0, jitter p95 2.13°, skate 0 | Good. Analysis 214 s on CPU |
| BlackWidowTrim.mov (deep, subject 0) | flips 16, jitter p95 13.3°, skate 0 | Was 21 / 21.7°. She is now found from frame 0 |
| test.mov with drawn boxes (frames 0, 45) | flips 0, jitter p95 0.54° | Without boxes the subject was a display-case suit |

### Codec v1 vs ACL (phase 3 gate, 2026-12-11)

`chaos_codec_bench` (build with `-DCHAOS_CODEC_BENCH=ON`): both codecs at 0.01 cm, 3 cm virtual vertices; errors
measured with our metric. Bytes are TRAK + SEGM for codec v1 and ACL's compressed buffer. CMU clips are the
official ASF/AMC files from mocap.cs.cmu.edu (subject 2 walk/run/jump/punch, subject 5 dance), kept in
`SampleTests/CMU/` (not committed).

| clip | frames | bones | raw bytes | v1 bytes | ACL bytes | v1/ACL | v1 max err cm | ACL max err cm |
|---|---|---|---|---|---|---|---|---|
| CMU 02_01 walk | 343 | 31 | 174244 | 32821 | 32621 | 1.01 | 0.0100 | 0.0160 |
| CMU 02_03 run | 173 | 31 | 87884 | 18302 | 17850 | 1.03 | 0.0100 | 0.0146 |
| CMU 02_04 jump | 483 | 31 | 245364 | 45811 | 44727 | 1.02 | 0.0100 | 0.0138 |
| CMU 02_05 punch | 1854 | 31 | 941832 | 160907 | 160405 | 1.00 | 0.0100 | 0.0134 |
| CMU 05_01 dance | 598 | 31 | 303784 | 56082 | 55339 | 1.01 | 0.0100 | 0.0140 |
| Landing.mp4 | 51 | 22 | 18564 | 3154 | 3783 | 0.83 | 0.0098 | 0.0140 |
| test.mp4 | 303 | 22 | 110292 | 19834 | 21051 | 0.94 | 0.0099 | 0.0128 |
| BlackWidowTrim.mov (deep, subject 0) | 55 | 22 | 20020 | 5233 | 5664 | 0.92 | 0.0100 | 0.0106 |
| test.mov (drawn boxes) | 109 | 22 | 39676 | 3655 | 2853 | 1.28 | 0.0097 | 0.0090 |

Gate met: codec v1 stays within 0.01 cm on every clip. Size is on par with ACL on CMU (1.00–1.03×), smaller on
most own clips; test.mov is 1.28× ACL (mostly held bones, where ACL's constant handling wins).

### Reader fuzzing (phase 3, 2026-12-11)

ASan + UBSan, libFuzzer, 15 minutes each, no crashes:

- `fuzz_container` on `fuzz/corpus` (now with a v1 clip): 216 M runs.
- `fuzz_clip` (new): swaps one chunk of a valid v1 clip for fuzzer bytes and re-hashes, so `decode_clip` sees
  hostile SKEL/TRAK/SEGM/CONF/CNTC/META payloads directly: 45 M runs, then 15 M runs (5 min) after the review fix
  changed the v1 layout. Seeds in `fuzz/corpus_clip`.
- `fuzz_fbx` (phase 4a): the FBX importer on `fuzz/corpus_fbx`. The first run found UB inside ufbx (its f64→i64
  clamp lets exactly 2^63 through, `ufbx.c:1124`); ufbx is now built without UBSan's float-cast check, and the input
  is kept as `regress_f64_to_i64.fbx`. Rerun: 11.8 M runs in 15 minutes, no crashes.

## Findings

- Single-camera capture cannot be perfect: depth and hidden limbs are guesses. Visible-only mode stops
  animating guesses.
- Geometric lifting (Taylor) needs a static level camera and an upright subject; film clips break it. The
  learned 3D model fixes most of that.
- Upright-trained detectors miss inverted people; the 180° pass found Black Widow at score 0.88 where upright
  detection missed her for 4 frames. It does **not** find the hovering, head-cropped Iron Man in test.mov:
  draw-a-box covers that.
- SAM 3D Body (about 1 s per person per frame on CPU) dominates analysis time, not detection.
- 3D root travel is useless for "is this person still": depth noise moved a static suit's root 1.5 m. Image
  space works.
- Averaging joint error hides one fast limb; bundling uses the worst joint.
- CoreML prints harmless `E5RT ... unbounded dimension` messages; process teardown after the models ran can drop
  buffered stdout (CLI stdout is line-buffered now).

## Open issues

1. BlackWidow still flips (16) and jitters (13.3° p95): the phase 2b gate is not met.
2. A camera cut inside a bundle with the same person in the same spot would be interpolated across the cut.
3. Bundling tolerance (2%) and cap (8 frames) are untuned guesses.
4. The Video view decodes from the start when seeking backwards (no seek); slow on long clips. Not yet
   clicked through in the running app.
5. SAM 3D Body runs on CPU; a GPU path would be the next big speed-up.
6. Deferred minors from the reviews (summarised):
   - Phase 0: temp file flags and fsync strength, `\r` in command params, >4 GiB payloads, 16-byte alignment
     unchecked, fuzzer stops at the hash.
   - Phase 1: newline in source path, no "relink source", cancel shown as an error, CRLF command logs, hashing on
     the UI thread, model creation not cancellable.
   - Phase 2: rigid-fill scale blow-up, long-gap fill alternation, >60 fps decimation without anti-aliasing,
     CNTC accepts trailing bits, contact overrides survive a subject change, IK knee twist at blend edges.
   - Phase 2b: `camera_moving` not shown in the app, cuts detected from luma only, model download not re-verified,
     models reload on every Analyse, v0 projects say "no analysis yet".

## Decisions and working agreements

- Licence: SAM 3D Body (SAM Licence) accepted for non-commercial use; re-check before any commercial release.
  Code dependencies stay permissive; FFmpeg LGPL-only, dynamically linked.
- AI rule: vision models may run offline; everything after them is deterministic. Agents may only drive the
  workflow, never produce animation data.
- Code: single-purpose methods; no god classes; MVC split (model, view, controller; window stays thin);
  every edit is an undoable, logged command.
- Git: never add, commit or push unless asked. Leave the user's local files alone (`.DS_Store`, `SampleTests/`).
- Docs: keep the spec and the blueprint current with every behaviour change.
