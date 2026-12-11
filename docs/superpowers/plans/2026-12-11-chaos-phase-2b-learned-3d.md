# Chaos Engine Phase 2b (Learned 3D body) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the Taylor lift with SAM 3D Body run per frame, so film-style clips (camera cuts, low angles, an inverted subject, blur, several people) solve to clean animation.

**Architecture:** A new `body3d` module runs SAM 3D Body on every YOLOX person box during analysis: a 512×512 crop goes through `backbone_fp32.onnx` and `decoder_fp16.onnx` (ONNX Runtime). Two small MLP heads read from `pipeline.gguf` give MHR parameters and camera. MHR forward kinematics and skinning (`body_model.lbs`) with the sparse `keypoint_mapping.bin` give 70 keypoints in camera space. The detection cache (`DETS` v1) stores those 70 keypoints per person, and analysis also stores shot cuts. In `solve`, a new `learned_lift` maps MHR-70 to the Halpe-26 layout, converts camera to world, and fills `Lifted3D` per shot. Rotations, contacts, foot lock, codec and viewer stay unchanged. Taylor lift and its 2D-only scale code are deleted at the end.

**Tech Stack:** C++23, ONNX Runtime 1.32 (CPU EP; CoreML EP tried, CPU fallback), Catch2. MHR decode and LBS are ported from AmmarkoV/SAM3DBody-cpp (MIT), pinned to one commit, with credit in the file header. No OpenCV, no ggml: GGUF heads are read with a ~60-line reader, and the crop uses the existing `pose2d/preprocess` affine.

**Spec:** `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` (amended 2026-12-11: §2, §3, §5 AI rule, §7, §8.2–8.4, §12, §15 phase 2b)

## Global Constraints

- "Every stage after the learned vision stage (detection, 2D joints, per-frame 3D body) is a deterministic algorithm … All network outputs are cached in the project as an input, so replaying the command log never re-runs a network."
- "LLM / AI agents may only drive the workflow (Director), never produce animation data. No agent is required to run the engine."
- "All module boundaries return `std::expected<T, chaos::Error>`. No exceptions cross a module boundary." ORT exceptions are caught inside `body3d`.
- "Conventions: right-handed, Y up, Z forward, metres, seconds." Camera space from the model is x right, y down, z away. World = (x, −y, −z), so a subject facing the camera faces +Z.
- Model files are never committed. CMake fetches them into the build tree, pinned by SHA-256, like `cmake/Models.cmake` does today.
- Owner rules: no `git add`/`commit`/`push` unless asked; single-purpose functions; MVC split in the app.
- Owner decision 2026-12-11: SAM Licence weights accepted for non-commercial use.

## Review Focus

1. Camera cut inside a clip: filter, fill and rotations must not smear across it. → Task 5 test "a cut splits filtering into two shots".
2. Inverted or airborne subject (no floor contact for the whole shot): contacts must be empty and no foot lock pulls the body. → Task 6 test "an inverted shot gives no contacts".
3. Several people with a crossing occluder: the tracker must keep the chosen subject. → Task 4 test "tracking keeps the subject when a larger box crosses it".
4. Old projects with a `DETS` v0 cache (2D only): they must re-analyse cleanly, not crash or solve with empty 3D. → Task 3 test "a v0 cache decodes as stale".
5. Model files missing or the backbone failing to load: the app opens and shows one clear error; analysis does not start. → Task 2 test "missing model dir is not_found".

---

## File structure

| File | Responsibility |
|---|---|
| `cmake/Models.cmake` | Fetch SAM 3D Body files (zip + fp32 backbone graph + fp16 decoder), SHA-256 pinned; `CHAOS_SAM3DB_DIR` |
| `src/body3d/gguf.h/.cpp` | Minimal GGUF v3 reader: F16/F32 tensors by name |
| `src/body3d/mhr.h/.cpp` | 519-float head output → MHR params; MHR FK + LBS; sparse keypoint map → 70 keypoints (port, MIT credit) |
| `src/body3d/body_estimator.h/.cpp` | Crop, ray and condition inputs, backbone + decoder sessions, heads, camera translation → `Body3D` per box |
| `src/media/shot_cuts.h/.cpp` | Luma histogram distance → cut frame indices |
| `src/pose2d/pose_types.h` | `Pose2D` gains `std::array<Vec3, 70> kp3d` and `bool has_3d` |
| `src/pose2d/detections_io.cpp` | `DETS` v1: adds kp3d per person and cut list; v0 decodes as `Errc::stale` |
| `src/project/analyze.cpp` | Runs `BodyEstimator` on every box; records cuts |
| `src/solve/learned_lift.h/.cpp` | MHR-70 → Halpe-26 world 3D, per-shot reject/fill/resample/filter → `Lifted3D` |
| `src/solve/solve_clip.cpp` | Uses `learned_lift`; cuts reset continuity |
| `src/solve/taylor_lift.*`, 2D-only parts of `clean2d.*` | Deleted in Task 7 |

---

### Task 1: Fetch and load the models

**Files:** Modify `cmake/Models.cmake`. Create `src/body3d/CMakeLists.txt`, `src/body3d/gguf.h/.cpp`. Test `tests/body3d/test_gguf.cpp`.

**Interfaces produced:** `CHAOS_SAM3DB_DIR` (compile definition, path of the `onnx/` folder). `Result<GgufTensors> read_gguf(path)`, where `GgufTensors` maps name → `{std::vector<int64_t> dims, std::vector<float> data}` (F16 widened to F32).

- [ ] Test: `read_gguf(CHAOS_SAM3DB_DIR "/pipeline.gguf")` holds `mhr_proj.fc0.weight` dims {1024,1024}, `mhr_proj.fc1.bias` dims {519}, `cam_proj.fc1.weight` dims {1024,3}; all values finite. A truncated copy (first 100 bytes) → `Errc::corrupt`.
- [ ] Run; expect FAIL (no target). Implement. Run; expect PASS.
- [ ] Models.cmake: `SAM3DBody-cpp-onnx-models.zip` (3,091,061,500 bytes) plus `backbone_fp32.onnx` and `decoder_fp16.onnx(.data)` from `huggingface.co/AmmarkoV/SAM3DBody-cpp-onnx-models`, all SHA-256 pinned. `backbone_fp32.onnx.data` is a copy of (or link to) the zip's `backbone.onnx.data`; Task 2's golden test proves the weights are right.

### Task 2: MHR decode, LBS and the body estimator

**Files:** Create `src/body3d/mhr.h/.cpp`, `src/body3d/body_estimator.h/.cpp`. Test `tests/body3d/test_body_estimator.cpp`.

**Interfaces produced:**
```cpp
inline constexpr int kMhrKeypoints = 70;   // order: sam-3d-body metadata/mhr70.py
struct Body3D { std::array<Vec3, kMhrKeypoints> kp; std::array<Vec2, kMhrKeypoints> kp2d; Vec3 cam_t; float focal_px; };
class BodyEstimator {  // move-only, owns two Ort sessions + heads + MHR model
 public:
  static Result<std::unique_ptr<BodyEstimator>> create(const std::filesystem::path& dir, bool coreml);
  Result<Body3D> estimate(ImageView img, const std::array<float, 4>& box);  // kp in camera space incl. cam_t, metres
};
```

- Port from SAM3DBody-cpp (pin the commit hash in the header comment): `fixed_aspect_bbox_size` (pad 1.25, aspect 0.75), ImageNet mean/std normalisation of RGB, `compute_ray_cond` (32×32 patch centres → (p − c)/f), `cond = {(bcx−cx)/fx, (bcy−cy)/fy, side/fx}`, `cffn_run` (Linear + ReLU + Linear), the 519 → 204 MHR parameter conversion (6D rotations, sin/cos pairs, scale/shape), `mhr_lbs_load` / `mhr_lbs_compute` (cm → m), and the `keypoint_mapping.bin` COO product (header: u32 rows 70, u32 cols 18566, u32 nnz; entries {u32 row, u32 col, f32 val}; col < 18439 is a vertex, else a skeleton joint). `body_cam_t` turns `[s, tx, ty]` into a camera translation. Focal length defaults to the image diagonal.
- [ ] Test "missing model dir is not_found".
- [ ] Golden test on `CHAOS_DEMO_IMAGE` (skier) with RTMPose's box: the 70 keypoints plus `cam_t`, projected with `focal_px`, land within 4 % of the box height of RTMPose's 2D points for nose, shoulders, elbows, wrists, hips, knees and ankles; left and right are not swapped; bone lengths are within the human range (thigh 0.30–0.55 m).
- [ ] Test "the same image twice gives bit-identical keypoints" (CPU EP).
- [ ] Run; expect FAIL. Implement. Run; expect PASS. Record per-crop time on the M4 Pro (CPU ≈ 1 s measured for the backbone) in the ledger; try the CoreML EP and keep it only if it loads and matches CPU within 1 mm.

### Task 3: Detection cache v1 and analysis

**Files:** Modify `src/pose2d/pose_types.h`, `src/pose2d/detections_io.cpp`, `src/project/analyze.h/.cpp`, `src/app/bake_cli.cpp`, app controller wiring. Create `src/media/shot_cuts.h/.cpp`. Tests: `tests/pose2d/test_detections_io.cpp`, `tests/media/test_shot_cuts.cpp`, `tests/project/test_analyze.cpp`.

**Interfaces produced:** `Pose2D::kp3d` (`std::array<Vec3, 70>`, camera metres) and `Pose2D::has_3d`. `DetectionCache::cuts` (`std::vector<int>` frame indices where a new shot starts). `std::vector<int> detect_cuts(std::span<const std::array<float, 64>> luma_hist)`. `analyze_video(video, hash, PoseEstimator&, BodyEstimator&, Progress&)`.

- [ ] Tests: v1 round-trip keeps kp3d and cuts bit-exact; "a v0 cache decodes as stale", so the project re-analyses; a payload with nnz/person counts beyond its size → `out_of_range`.
- [ ] Shot-cut tests: a synthetic sequence with one histogram jump gives one cut; a slow fade gives none; a single-frame flash gives none (cut = distance > max(6 × clip median, 0.25), and the next frame stays far from the pre-cut frame).
- [ ] Analysis runs `BodyEstimator` on every box with `box_score ≥ 0.5`. Boxes below that keep 2D only (`has_3d = false`). Progress counts crops.
- [ ] Run; expect FAIL. Implement. Run; expect PASS.

### Task 4: Subject tracking with 3D

**Files:** Modify `src/pose2d/subject_track.cpp`. Test `tests/pose2d/test_subject_track.cpp`.

- [ ] Test "tracking keeps the subject when a larger box crosses it": the frame-to-frame match cost becomes box IoU plus normalised 3D pose distance (root-relative, mean over the 13 body keypoints). This test fails with IoU alone.
- [ ] Test: tracking restarts at a cut by choosing the box nearest in 3D pose to the subject's last pose, not by IoU.
- [ ] Run; expect FAIL. Implement. Run; expect PASS.

### Task 5: Learned lift per shot

**Files:** Create `src/solve/learned_lift.h/.cpp`. Modify `src/solve/solve_clip.h/.cpp`. Tests `tests/solve/test_learned_lift.cpp` and the synthetic-motion helper.

**Interfaces produced:**
```cpp
// Tracked per-frame MHR-70 (camera space) → Halpe-26 world joints → per-shot reject, fill, resample, filter → Lifted3D.
Result<Lifted3D> learned_lift(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                              std::span<const int> cuts, float height_m);
```

- MHR-70 → Halpe-26: copy the matching names (nose, eyes, ears, shoulders, elbows, wrists [41/62], hips, knees, ankles, big toes, small toes, heels). Neck = MHR 69. Hip centre = mid hips. Head top = nose + 1.6 × (ear midpoint − neck) projected onto the neck→ear-midpoint direction.
- World = (x, −y, −z) of camera space (incl. `cam_t`). Root motion per shot is relative to the first frame of the shot.
- Reject a joint whose bone length jumps above 1.15 × the shot median, or whose speed exceeds 12 m/s (hands and feet 20 m/s). Fill with the existing short/long gap rules in 3D. Resample to the uniform rate. Then `butterworth_zero_lag` on x, y, z with the existing per-region cutoffs, run per shot.
- Scale: bone lengths rescaled so the median standing height equals `height_m`.
- [ ] Tests: synthetic walk projected to fake MHR-70 with noise σ = 2 cm → filtered joints within 1.5 cm RMS of the truth; "a cut splits filtering into two shots" (a 1 m jump in root at the cut stays a step, not a ramp); an upside-down synthetic pose keeps its head below its hips in world space (no forced upright).
- [ ] `solve_clip` calls `learned_lift` instead of the 2D chain + `taylor_lift`. `solve_rotations`' hemisphere guard and side carry reset at cuts.
- [ ] Run; expect FAIL. Implement. Run; expect PASS. Full suite green.

### Task 6: Contacts and moving-camera flag

**Files:** Modify `src/solve/contacts.cpp`, `src/solve/solve_clip.h` (`SolveMetrics` gains `bool camera_moving`).

- [ ] Test "an inverted shot gives no contacts". Contacts are found per shot; height is measured from the shot's lowest ankle percentile, as today.
- [ ] `camera_moving` is true when the median per-frame change of `cam_t` direction exceeds 0.5° while the subject's hip speed in camera space is below 0.2 m/s. `--eval` prints it.
- [ ] Run; expect FAIL. Implement. Run; expect PASS.

### Task 7: Delete the Taylor lift, update eval and docs

**Files:** Delete `src/solve/taylor_lift.*`, `tests/solve/test_taylor_lift.cpp`, and the scale/reject/fill code in `clean2d.*` that only the 2D lift used (keep what `learned_lift` reuses). Modify `tests/CMakeLists.txt` and `src/solve/CMakeLists.txt`.

- [ ] Full suite green; fuzz the `DETS` v1 decoder for 60 s, clean.
- [ ] `--eval` on `SampleTests/test.mp4` and `SampleTests/BlackWidowTrim.mov` (subject chosen). Targets: flips 0, jitter p95 ≤ 3.0°, skate ≤ 1 cm on test.mp4. BlackWidow: the landing pose is upright, the inverted shot stays inverted, and there is no smear at the cut (checked in the viewer). Record the numbers in the ledger.
- [ ] Commit only if the owner asks.
