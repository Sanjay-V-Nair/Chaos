# Phase 4c: Similarity Scores, Refine and Auto-tune Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Show per frame how well the motion and the user's rig match the video, and improve the match with an undoable Refine switch and an Auto-tune button.

**Architecture:** `solve` gains a camera fit, per-frame observations, score measures and a Ceres solver that runs per shot inside `solve_clip`. `project` turns a cache, session and clip into scores, and picks the Hold value. The app draws two strips and runs refined bakes on its worker thread.

**Tech Stack:** C++23, CMake FetchContent, Ceres 2.2.0, Eigen 3.4.0, Catch2, Dear ImGui.

**Spec:** `docs/superpowers/specs/2026-12-25-chaos-phase-4c-similarity-design.md`

## Global Constraints

- Ceres commit `85331393dc0dff09f6fb9903ab0c4bfa3e134b01` (tag 2.2.0, github.com/ceres-solver/ceres-solver); Eigen commit `3147391d946bb4b6c68edd901f2add6ac1f31f8c` (tag 3.4.0, gitlab.com/libeigen/eigen). No other new dependency.
- Ceres and `refine.cpp` compile with `-O2` in every build type. Ceres prints nothing. `num_threads = 1`.
- Same project, same output: two bakes are bit-identical. With Refine off, the baked clip changes only by the meta line `refine=0`.
- The detections cache format does not change.
- Every user edit is a logged, undoable command. Single-purpose functions; MVC split.
- Tests run serially (`ctest --preset debug`, no `-j`). Commit per task; never push. Never stage `.DS_Store` or `SampleTests/`.
- Commit trailer: `Co-Authored-By: Claude Opus 5.6 <noreply@anthropic.com>`.

## Review Focus

1. Refine on, then a material colour, texture or rig edit: must not re-run the solver (Task 6 test).
2. Undo right after a cancelled refine bake: the old clip is current again and exports (Task 6 test).
3. A person who leaves the frame, or a clip whose 2D points are mostly unseen: grey cells, no crash, no NaN (Tasks 2 and 4 tests).
4. A near-still clip with almost no jitter: Refine must not be rejected only because 10% of nothing is nothing (Task 5 test; ruling there).
5. Opening a `.chaos` file, or another project, after scores were shown: old strips disappear (Task 3 test).

---

### Task 1: Camera and observations

**Files:** Create `src/solve/observations.{h,cpp}`, `src/solve/camera.{h,cpp}`, `tests/solve/test_camera.cpp`. Modify `src/solve/learned_lift.cpp` (move `kHalpeToMhr` to `observations.h`), `src/solve/CMakeLists.txt`, `tests/CMakeLists.txt`, `tests/solve/synthetic_motion.{h,cpp}`.

**Interfaces — Produces:**

```cpp
// observations.h
inline constexpr std::array<int, 14> kScoredBones{LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm, RightLowerArm, RightHand,
    LeftUpperLeg, LeftLowerLeg, LeftFoot, LeftToes, RightUpperLeg, RightLowerLeg, RightFoot, RightToes};
struct SeenJoint { float u = 0, v = 0, score = 0; Vec3 net{}; };  // score 0 = below 0.3; net: network 3D, world axes, camera at 0
struct FrameView { float box_side = 0; bool has_3d = false; std::array<SeenJoint, 14> joints; };  // box_side 0 = nobody; longer box side
// The source frame nearest in time, from the same shot and at most 1.5 source intervals away, per baked frame.
std::vector<FrameView> observe(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                               std::span<const int> source_cuts, const BodyAnim& anim);
// camera.h
struct Camera { double f, cx, cy; };
Result<Camera> fit_camera(std::span<const std::optional<Pose2D>> track);  // least squares, joint score >= 0.6
std::array<double, 2> project(const Camera&, Vec3 world, Vec3 t);         // camera space = (x, -y, -z) + t
std::optional<Vec3> fit_translation(const Camera&, std::span<const Vec3, kBoneCount> joints, const FrameView&, Vec3 seed);
// tests: synthetic_motion.h
void make_perspective(Synthetic&, const Camera&, float sigma_px, std::uint32_t seed);  // rewrites the 2D points and boxes from the true joints
```

`observe` takes timing, frame count and baked cuts from `anim`. `fit_translation` returns nullopt with fewer than 4 seen joints. `fit_camera` returns `Errc::invalid_argument` "too few points to find the camera" under 50 pairs, and also when the fitted focal length is not finite and positive.

- [ ] **Step 1:** Write failing tests:
  - `fit_camera recovers a known camera`: walk, 2 s, camera {1500, 640, 480}, noise 0: f within 1, cx and cy within 1.
  - `fit_camera needs 50 points`: a 2-frame track gives `invalid_argument`.
  - `fit_translation finds the camera offset`: joints projected with t = {0.2, 0.1, 4}, seed {0, 0, 3}: each component within 1 mm; 3 seen joints: nullopt.
  - `observe never borrows a frame across a cut`, and `observe leaves box_side 0 where nobody is tracked`.
- [ ] **Step 2:** Run `cmake --build --preset debug && ctest --preset debug -R 'fit_|observe'`. Expected: build fails, names undefined.
- [ ] **Step 3:** Implement. `fit_translation` is 3-unknown Gauss–Newton, at most 30 iterations, depth clamped to 0.2 m.
- [ ] **Step 4:** Re-run. Expected: PASS; the existing `learned_lift` tests still pass.
- [ ] **Step 5:** Commit `feat(solve): recover the camera from cached keypoints`.

### Task 2: Score measures

**Files:** Create `src/solve/score.{h,cpp}`, `tests/solve/test_score.cpp`; modify both CMake lists.

**Interfaces — Consumes:** Task 1. **Produces:**

```cpp
struct PosedFrame { std::array<Vec3, kBoneCount> joints{}; std::array<bool, kBoneCount> mapped{}; };
struct VideoScore { float match, err_px, err_pct, pos_cm, dir_deg, bend_deg; bool feet_hold; };
struct RigScore { float match, dir_deg, slide_cm; };
struct ClipScores { std::vector<std::optional<VideoScore>> video; std::vector<std::optional<RigScore>> rig; };
std::vector<std::optional<VideoScore>> score_video(std::span<const PosedFrame>, const Contacts&, std::span<const int> cuts, const Camera&, std::span<const FrameView>);
// metres_per_unit: subject size over rig size.
std::vector<std::optional<RigScore>> score_rig(std::span<const PosedFrame>, float metres_per_unit, const Contacts&, std::span<const int> cuts, const Camera&, std::span<const FrameView>);
float mean_match(std::span<const std::optional<VideoScore>>);  // -1 when nothing is scored; same overload for RigScore
```

Formulas: Video match = clamp(100 × (1 − err_pct / 8)); err_pct is the mean 2D distance over seen joints / box_side × 100. Rig match = min(100 × (1 − dir_deg / 30), 100 × (1 − slide_cm / 10)), clamped. `pos_cm` uses similarity Procrustes over the 14 joints against `net`. `feet_hold`: every planted ankle is within 1 cm horizontally of where its run started. A frame needs at least 4 seen, mapped joints, else nullopt. When `has_3d` is false, `pos_cm`, `dir_deg` and `bend_deg` are −1 ("not known").

- [ ] **Step 1:** Failing tests:
  - `a perfect pose scores 100`: `err_pct < 0.05`, `match > 99`, `pos_cm < 0.1`.
  - `a known 2D offset scores as defined`: one frame with all 14 joints seen, whose wrists are both moved by 7% of the box: `err_pct` ≈ 1.0 ± 0.15 and match ≈ 87.5 ± 2. Set `u`, `v` directly; the translation fit absorbs a little.
  - `Procrustes ignores scale, turn and offset`: `net` scaled 1.3, turned 40° and moved: `pos_cm < 0.1`.
  - `a bent elbow shows in bend and direction`: one forearm turned 20° in the elbow's bending plane in `net`: bend difference averaged over 4 hinges = 5 ± 0.5.
  - `rig match falls with limb direction, not with proportions`: joints scaled ×2 with longer legs: `dir_deg < 3`; one arm turned 60° in the image plane: match drops.
  - `rig match falls when a planted foot slides`: 5 cm slide: `slide_cm` = 5 ± 0.1 and match ≤ 50.
  - `a frame without the subject has no score`; every returned number is finite.
- [ ] **Step 2:** Run `ctest --preset debug -R 'scores|Procrustes|rig match|bent elbow|without the subject'`. Expected: build fails.
- [ ] **Step 3:** Implement. Procrustes rotation: Horn's quaternion method, largest eigenvector by power iteration on the shifted 4×4 matrix (Eigen is not needed).
- [ ] **Step 4:** Re-run. Expected: PASS. **Step 5:** Commit `feat(solve): per-frame video and rig scores`.

### Task 3: Scores in the app and CLI

**Files:** Create `src/project/score_session.{h,cpp}`, `src/app/ui/score_strip.{h,cpp}`, `tests/project/test_score_session.cpp`, `tests/app/test_score_strip.cpp`. Modify `src/project/analyze.{h,cpp}`, `src/app/ui/app_model.h`, `app_controller.{h,cpp}`, `panels.{h,cpp}`, `src/app/bake_cli.cpp`, CMake lists, `tests/app/test_app_controller.cpp`, `tests/app/test_panels.cpp`.

**Interfaces — Produces:**

```cpp
// analyze.h: the subject's track, extracted from solve_session
Result<std::vector<std::optional<Pose2D>>> session_track(const DetectionCache&, const SessionModel&);
// score_session.h; rig may be null
Result<ClipScores> score_clip(const DetectionCache&, const SessionModel&, const Clip& clip, const RigMotion* rig);
// score_strip.h
std::uint32_t score_color(float match);  // IM_COL32: red 0, yellow 50, green 100
// Draws one strip; returns the frame clicked or dragged to.
std::optional<std::size_t> score_strip(const char* label, std::size_t frames, std::size_t current, const std::function<std::optional<float>(std::size_t)>& match);
// app_model.h: std::optional<ClipScores> scores;
// app_controller.h: private void rescore();  // after rebake_rig
```

- [ ] **Step 1:** Failing tests, on a shared helper `DetectionCache synthetic_cache(Motion, double seconds)` in `synthetic_motion` (perspective, noise 1 px):
  - `score_clip scores a solved walk`: one entry per clip frame; `mean_match(video) > 70`.
  - `score_clip scores the rig`, using a retarget onto a rig from `rig_builders.h`: a rig entry wherever a video entry exists.
  - `score_color runs red to green`, comparing the red and green channels at 0, 50 and 100.
  - Controller: `scores follow the clip`: after a bake `model.scores` is set; after `open_chaos` and after `open_project` of a project with no analysis it is empty.
  - Panels: extend the draw test to a model with scores and a rig; no NaN extents.
- [ ] **Step 2:** Run `ctest --preset debug -R 'score|panels'`. Expected: FAIL.
- [ ] **Step 3:** Implement. Strips sit under the time slider and span its width; grey for nullopt; a white line marks the current frame; hover shows "Frame N: 87". More frames than pixels: each pixel column shows its worst frame. Below: this frame's measures and both averages, "not known" for −1. A click pauses and sets `time_s = start_s + frame / rate_hz`. A failed `score_clip` leaves scores empty and shows its message in the panel.
- [ ] **Step 4:** `--eval` prints a second line `video_match: %.1f err_pct: %.2f`, or `scores: unavailable: <reason>` with exit code still 0. It gains ` rig_match: %.1f` when the session has a rig.
- [ ] **Step 5:** Re-run. Expected: PASS. Run `chaos_app --eval` on copies of `SampleTests/Testt` and `Testtt` in the scratch folder. Expected: `err_pct` near 3.8 and 1.5.
- [ ] **Step 6:** Commit `feat(app): score timeline`.

### Task 4: Ceres and the shot solver

**Files:** Create `cmake/Ceres.cmake`, `src/solve/refine.{h,cpp}`, `tests/solve/test_refine.cpp`. Modify `CMakeLists.txt` (include under `CHAOS_MEDIA`), `src/solve/CMakeLists.txt`, `src/solve/rotations.{h,cpp}` (expose `clamp_limits` as `void clamp_to_limits(BodyAnim&)`), `tests/CMakeLists.txt`.

**Interfaces — Consumes:** Task 1. **Produces:**

```cpp
struct SolveHooks { const std::atomic<bool>* cancel = nullptr; std::atomic<float>* fraction = nullptr; };
struct FrameRange { std::size_t first, last; };  // inclusive, inside one shot
inline constexpr std::size_t kPieceFrames = 300, kPieceOverlap = 30;
// The range's frames with joint angles and root moved onto the 2D points; no limits or foot lock applied.
// Errc::cancelled on cancel; any solver failure is an error the caller may ignore.
Result<BodyAnim> refine_range(const BodyAnim&, const Contacts&, const Camera&, std::span<const FrameView>, FrameRange, const SolveHooks&);
std::vector<FrameRange> refine_pieces(FrameRange shot);
```

- [ ] **Step 1:** Write `cmake/Ceres.cmake`. This shape was proven in a scratch build with sanitizers:
  - Fetch Eigen by tag, shallow, `SOURCE_SUBDIR do-not-build`. Make `Eigen3::Eigen` an `INTERFACE IMPORTED GLOBAL` target with a SYSTEM include and `EIGEN_MPL2_ONLY`.
  - Write `Eigen3Config.cmake` (sets `Eigen3_FOUND`, `Eigen3_VERSION`, `EIGEN3_INCLUDE_DIRS`) and `Eigen3ConfigVersion.cmake` into `${CMAKE_BINARY_DIR}/eigen_config`, and point `Eigen3_DIR` there, because Ceres calls `find_package(Eigen3)`.
  - Cache OFF: `GFLAGS SUITESPARSE ACCELERATESPARSE LAPACK EIGENMETIS USE_CUDA BUILD_TESTING BUILD_EXAMPLES BUILD_BENCHMARKS BUILD_SHARED_LIBS PROVIDE_UNINSTALL_TARGET`. ON: `MINIGLOG EIGENSPARSE`. `MINIGLOG_MAX_LOG_LEVEL` = −2 (errors only). `CMAKE_POLICY_VERSION_MINIMUM` 3.5 for this include only.
  - Fetch Ceres by tag, shallow, SYSTEM. `target_compile_options(ceres PRIVATE -O2 -w)`.
  - After each fetch, compare `git rev-parse HEAD` with the pinned commit and stop with `FATAL_ERROR` on a mismatch (a shallow fetch cannot take a commit).
- [ ] **Step 2:** Configure and build. Expected: success. The first build of Ceres takes about a minute.
- [ ] **Step 3:** Failing tests:
  - `refine recovers a disturbed walk`: 3 s true walk, joints turned by smooth sines (5° amplitude, 0.2–1 Hz, fixed seed), 2D noise 1% of the box with 3% outliers at 10%. The mean limb joint error (hips-relative) falls to at most 60% of its start.
  - `refine gives the same bits twice`.
  - `refine stops when cancelled`: cancel already set gives `Errc::cancelled`.
  - `refine survives unseen joints`: every score 0 leaves the pose within 0.1°, all values finite.
  - `refine_pieces cover a long shot`: 1..300 frames: one piece; 700 frames: consecutive pieces overlap by exactly 30, none exceeds 300, all frames covered; no last piece shorter than 31 frames.
- [ ] **Step 4:** Run `ctest --preset debug -R refine`. Expected: FAIL.
- [ ] **Step 5:** Implement. Unknowns per frame: 22 rotation vectors (`q = q0 · exp(d)`), a root offset and a camera translation. All 22 bones have unknowns; the pull holds those with no evidence. Residuals and scales:

| Term | Residual | Loss |
|---|---|---|
| 2D, per seen joint | distance × score / (0.015 × box_side) | Cauchy 1.5 |
| Pull | d / 8°, root offset / 0.05 m | none |
| Smoothness, second difference, not across a cut | d / 1°, root offset / 0.005 m, camera / 0.02 m | none |
| Planted ankle, each axis | (position − foot-lock position) / 0.01 m | none |

  `SPARSE_NORMAL_CHOLESKY` with `EIGEN_SPARSE`, at most 30 iterations, one thread, logging silent, one `AutoDiffCostFunction` type per term. A camera translation starts from `fit_translation`, seeded by the frame before. An `IterationCallback` reads `cancel` and writes `fraction`. Compile `refine.cpp` with `-O2`.
- [ ] **Step 6:** Re-run. Expected: PASS, each refine test under 15 s. **Step 7:** Commit `feat(solve): Ceres shot solver`.

### Task 5: Refine in the solve chain, session and CLI

**Files:** Modify `src/solve/solve_clip.{h,cpp}`, `src/project/session.{h,cpp}`, `src/project/analyze.{h,cpp}`, `src/app/bake_cli.cpp`, `tests/solve/test_solve_clip.cpp`, `tests/project/test_session.cpp`, `tests/project/test_analyze.cpp`.

**Interfaces — Produces:**

```cpp
// solve_clip.h
struct RefineReport { int shots = 0, kept = 0; std::string note; };  // note: why shots were not kept
// SolveSettings: + bool refine = false; + SolveHooks hooks;   SolvedClip: + RefineReport refine;
struct ShotQuality { float err_pct, jitter_p95_deg, skate_m; int flips; };
bool keep_refined(const ShotQuality& before, const ShotQuality& after);
// session.h: bool refine = false;  std::unique_ptr<Command> make_set_refine(SessionModel&, bool on);  // "set_refine", "0" or "1"
// analyze.h
Result<SolvedClip> solve_session(const DetectionCache&, const SessionModel&, const SolveHooks& = {});
struct Bake { Clip clip; RefineReport refine; };
Result<Bake> bake_session(const DetectionCache&, const SessionModel&, const SolveHooks& = {});  // bake_clip returns its clip
```

`solve_clip` order: … `lock_feet` → per shot: refine its pieces, blend overlaps linearly (slerp for rotations), `clamp_to_limits`, `lock_feet`, `keep_refined` → `rest_unseen_bones`. Hold still is not repeated.

**Ruling (design gap):** jitter may rise by 10% or by 0.1°, whichever is larger, so near-still clips can still be refined.

- [ ] **Step 1:** Failing tests:
  - `keep_refined applies the limits`: from {3, 2.0, 0.001, 0}: {1, 2.19, 0.0029, 0} kept; error 3 → 3 rejected; jitter 2.21 rejected; skate 0.0032 rejected; one flip rejected; from jitter 0.05, 0.14 kept.
  - `refine lowers the 2D error of a solved walk`, on a perspective walk whose cached 3D is disturbed: after < before; `report.kept == 1`; skate at most 0.2 cm above before.
  - `garbage 2D points leave the shot unrefined`: random points: result bit-identical to refine off; `kept == 0`; note not empty.
  - `two shots are refined apart`: the person placed 1 m away after a cut: `shots == 2`; the first frame after the cut does not blend with the one before.
  - `refine keeps unseen legs at rest` (full_body false).
  - `a cancelled refine is an error`, `Errc::cancelled`.
  - Session: `set_refine` do, undo, redo, log round trip; params "2" rejected.
  - Bake: `refine off changes only the meta line`, `a refined bake is deterministic`.
- [ ] **Step 2:** Run `ctest --preset debug -R 'refine|keep_refined|two shots|garbage'`. Expected: FAIL.
- [ ] **Step 3:** Implement. Only cancel is an error; a missing camera or a failed solve becomes the note and a log line. CLI: `--refine 0|1`, and print `refine: kept K of N shots` when on.
- [ ] **Step 4:** Re-run, then the whole suite. Expected: PASS. **Step 5:** Commit `feat(solve): undoable Refine with keep-or-reject`.

### Task 6: Refined bakes on the worker thread

**Files:** Modify `src/app/ui/app_model.h`, `app_controller.{h,cpp}`, `panels.cpp`, `tests/app/test_app_controller.cpp`, `tests/app/test_panels.cpp`.

**Interfaces — Produces:**

```cpp
// app_model.h: bool clip_stale = false;  // the clip does not match the session: a bake is running or was cancelled
// app_controller.h
void set_refine(bool on);  // command, then re-bake
void bake_again();
private:
using Work = std::function<std::function<void()>()>;  // runs on the worker; the returned step runs on the main thread in tick()
void start_work(std::string status, Work work);       // start_job now loads the networks inside a Work
void start_refined_bake();
void apply_bake(Result<Bake> result, std::string key);
static std::string solve_key(const SessionModel&);     // every field the solve reads, and nothing about rig or materials
std::string baked_key_;                                // solve_key of model.clip; cleared when detections or project change
```

`rebake()`: same key as `baked_key_` and a clip present → `clip_stale = false`, only `rebake_rig` and `rescore`. Refine off → today's direct bake. Refine on → `start_refined_bake`, which copies the cache and session. `slot_` becomes `std::optional<std::function<void()>>`.

- [ ] **Step 1:** Failing tests, on a project made with `Project::create` and `store_detections(synthetic_cache(...))` so no network runs:
  - `refine bakes on the worker and keeps the old clip meanwhile`: right after `set_refine(true)`: `busy`, `clip_stale`, clip unchanged; after ticks: not stale, meta has `refine=1`, status "refined 1 of 1 shots".
  - `export is refused while the clip is out of date`: no file written.
  - `cancel keeps the edit, and bake again finishes it`: `session().refine` stays true, `clip_stale` true, status "bake cancelled: the clip is out of date"; `bake_again` clears it.
  - `undo after a cancelled refine makes the old clip current`: not stale, not busy, export works.
  - `a material or rig edit does not solve again`: with Refine on and baked, `set_material_color` leaves `busy` false.
  - `closing during a refined bake joins cleanly`.
- [ ] **Step 2:** Run `ctest --preset debug -R 'controller|refine|cancel|undo after|material or rig'`. Expected: FAIL.
- [ ] **Step 3:** Implement. Subject window: a "Refine" checkbox with the tooltip "Moves the pose onto the body seen in the video.\nKept only where the match improves." The status area shows "Bake again" while stale and not busy. `refuse_if_busy` now says "working: cancel it first".
- [ ] **Step 4:** Re-run. Expected: PASS, including the analysis and box-tracking tests. **Step 5:** Commit `feat(app): Refine runs in the background`.

### Task 7: Auto-tune

**Files:** Create `src/project/tune.{h,cpp}`, `tests/project/test_tune.cpp`. Modify `src/project/CMakeLists.txt`, `app_controller.{h,cpp}`, `panels.cpp`, `tests/CMakeLists.txt`, `tests/app/test_app_controller.cpp`.

**Interfaces — Produces:**

```cpp
inline constexpr std::array<float, 8> kHoldGrid{0, 2, 4, 6, 8, 10, 14, 20};
float tune_cost(float err_pct, const SolveMetrics&);  // err% + 0.5 * jitter p95 deg + 0.5 * skate cm + flips
// Lowest cost over the user's current value and the grid, in that order; only a strictly lower cost replaces the best so far.
Result<float> best_hold(std::span<const float> grid, float current, const std::function<Result<float>(float)>& cost);
Result<float> tune_hold(const DetectionCache&, const SessionModel&, const SolveHooks&);
// app_controller.h: void auto_tune();
```

- [ ] **Step 1:** Failing tests: `tune_cost` on {1.0, jitter 2, skate 0.01 m, 1 flip} = 3.5; `best_hold` finds a known minimum, keeps the current value on a tie, skips a failing value, fails when all fail, and passes on `cancelled` at once. Controller: `auto-tune is one undoable step`: if the value changes, one `set_hold_deg`, and one undo restores it; otherwise status "auto-tune: Hold still is already best" and no command.
- [ ] **Step 2:** Run `ctest --preset debug -R 'tune|best_hold'`. Expected: FAIL.
- [ ] **Step 3:** Implement on `start_work`; progress is value index / 9 (pass only `cancel` on to the solve). Button "Auto-tune", tooltip "Tries several Hold still values and keeps the best."
- [ ] **Step 4:** Re-run. Expected: PASS. **Step 5:** Commit `feat(app): auto-tune Hold still`.

### Task 8: Real clips and documents

**Files:** Modify `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` (§8.4, §9.3, dependency table), `docs/PROJECT_STATUS.md`, `reports/chaos-engine-blueprint.html`.

- [ ] **Step 1:** Copy `SampleTests/Testt` and `Testtt` to the scratch folder and bake each with `--refine 1`, once per clip, in parallel. Expected: both kept; `--eval` median error at most 1.3 and 1.1; jitter at most 10% above unrefined; debug build under 15 s each for the solve.
- [ ] **Step 2:** Bake twice and compare files with `cmp`. Expected: identical.
- [ ] **Step 3:** Open the app on a copy, load the rig, switch Refine on, click the strip, export. Expected: strips drawn, no error in `~/Library/Logs/Chaos Engine`.
- [ ] **Step 4:** Update the three documents: what was built, the real numbers, what was not tested (cuts and moving cameras on real clips, shots over 300 frames).
- [ ] **Step 5:** Whole suite: `ctest --preset debug`. Expected: all pass. **Step 6:** Commit `docs: phase 4c built`.
