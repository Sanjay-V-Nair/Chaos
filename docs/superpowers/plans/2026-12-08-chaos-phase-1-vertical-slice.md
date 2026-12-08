# Chaos Engine Phase 1 (Vertical slice) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A video clip goes in; 2D joints are detected, cached in a project folder, naively lifted to 3D, written as a `.chaos` v0 file, and played back as a skeleton in the Vulkan viewport. The file reads back identically.

**Architecture:** New static libraries: `chaos_media` (FFmpeg decode), `chaos_pose2d` (YOLOX person detector + RTMPose-m Halpe-26 through ONNX Runtime), `chaos_solve` (naive lift), `chaos_project` (project folder, session commands, analysis job). `codec` gains the v0 clip payloads. The app gains an orbit camera, a Vulkan line renderer and an MVC UI, plus a headless `--bake` mode used by CTest. Analysis runs on one worker thread that decodes and infers frame by frame; frames are dropped once inferred, so memory does not grow with clip length.

**Tech Stack:** Phase 0 stack, plus FFmpeg n8.1.3 (LGPL build from source, shared libs, VideoToolbox), ONNX Runtime 1.32.0 (official osx-arm64 build, CoreML EP), RTMPose-m Halpe-26 256×192 and YOLOX-m HumanArt 640×640 ONNX models from OpenMMLab, glslc.

**Spec:** `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` (§7–8, §10, §12, §15 phase 1)

**Starting point:** Phase 0 committed (`4529db6`). 36 tests pass.

## Global Constraints

- Everything in the Phase 0 plan's Global Constraints still holds (C++23, `chaos::Result` at every boundary, permissive licences, no Unity, Vulkan 1.3 core only, no wide lines).
- FFmpeg is built LGPL-only (never `--enable-gpl` or `--enable-nonfree`) and linked as shared libraries.
- Model weights and ORT binaries are downloaded at configure time into the build directory, pinned by SHA-256, and never committed. The licence of COCO-trained weights is an open question that blocks shipping, not building.
- Trained models only produce 2D keypoints. Everything after `pose2d` is plain algorithms.
- Determinism: same input + same build + CPU EP → identical detections and identical `.chaos` bytes. CoreML may differ in low bits; detections are cached, so later stages stay deterministic.
- Canonical conventions: right-handed, Y up, Z forward, metres, seconds. Default subject height 1.75 m.
- `.chaos` v0 is development-only: phase 3 replaces it and readers will not support it.
- Video frames are not retained after inference. Memory during analysis is O(1) in clip length, apart from the detections themselves.

**Deviations from the design, decided here:**
- Phase 1 stores 26 Halpe joint **positions** in `SKEL`/`SEGM` v0, not 52-bone local rotations. Rotations on the canonical skeleton need the phase 2 solver; v0 is throwaway by spec.
- Image input (stills) moves to phase 5 with key poses. Phase 1 decodes video only. FFmpeg can still open a single JPEG as a one-frame video, and the tests use that.
- OpenCV, Eigen, VMA and Taskflow are not needed yet. Bilinear affine crop and 4×4 camera math are small enough to write; one host-visible buffer does not need VMA. One worker thread replaces the Taskflow pipeline until profiling says otherwise.
- No file dialog library: paths are typed into the UI.

## Review Focus

1. A phone video with rotation metadata (portrait clip stored landscape) must decode upright, or RTMPose sees a sideways person. → Task 2.
2. Re-opening a project whose source video changed or moved must warn and mark the cached detections stale, never silently reuse them. → Task 7.
3. A clip where the subject leaves the frame, or no one is ever visible, must still bake: missing frames carry the last pose with confidence 0, and an all-empty clip is a clear error, not a crash. → Tasks 4 and 5.
4. Cancelling analysis, or closing the window mid-analysis, must stop the worker promptly, cache nothing partial, and exit cleanly. → Task 8.
5. Missing model files must give an error naming the missing path; an unavailable CoreML EP must fall back to CPU with a warning. → Task 3.

---

## File structure

```
cmake/FFmpeg.cmake                ExternalProject build of FFmpeg n8.1.3 + imported targets
cmake/Models.cmake                ONNX Runtime + the two model zips, pinned by SHA-256
src/core/error.h                  + Errc::missing_chunk, Errc::cancelled, Errc::no_subject
src/core/hash.h, hash.cpp         hash_file (XXH64, hex)
src/core/image.h                  ImageView (shared by media and pose2d)
src/core/math.h                   Vec3 (shared by solve and app)
src/media/video_decoder.h, .cpp   VideoDecoder: frames as RGB24 + time in seconds
src/pose2d/pose_types.h           Keypoint, Pose2D, kHalpe* tables (no ORT include)
src/pose2d/preprocess.h, .cpp     letterbox, affine crop, SimCC decode (pure, testable)
src/pose2d/pose_estimator.h, .cpp ORT sessions, detect()
src/pose2d/detections_io.h, .cpp  per-frame detections <-> container bytes
src/pose2d/subject_track.h, .cpp  pick one subject across frames by IoU
src/solve/naive_lift.h, .cpp      2D track -> 3D joints
src/codec/clip_v0.h, .cpp         SKEL/SEGM/META v0 payloads
src/project/session.h, .cpp       SessionModel + its commands
src/project/project.h, .cpp       project folder: manifest, cache, command log
src/project/analyze.h, .cpp       analysis job (decode + detect) and bake (track + lift + encode)
src/app/orbit_camera.h, .cpp      view-projection math
src/app/skeleton_renderer.h, .cpp Vulkan line pipeline
src/app/shaders/lines.vert, .frag
src/app/ui/app_model.h            model: project, clip, playback state
src/app/ui/app_controller.h, .cpp controller: actions, worker thread
src/app/ui/panels.h, .cpp         views: ImGui panels
tests/media, tests/pose2d, tests/solve, tests/codec, tests/project, tests/app
```

---

### Task 1: LGPL FFmpeg build and license check

**Files:**
- Create: `cmake/FFmpeg.cmake`, `tests/media/test_ffmpeg_build.cpp`
- Modify: `CMakeLists.txt` (include `cmake/FFmpeg.cmake` when `CHAOS_MEDIA`, default ON; off in the fuzz preset), `tests/CMakeLists.txt`

**Interfaces:**
- Produces: imported shared targets `ffmpeg::avformat`, `ffmpeg::avcodec`, `ffmpeg::avutil`, `ffmpeg::swscale`, each depending on the ExternalProject target `ffmpeg_ep`.

`ExternalProject_Add(ffmpeg_ep)` builds tag `n8.1.3` from `https://github.com/FFmpeg/FFmpeg.git` (shallow) with:
`--prefix=<install> --enable-shared --disable-static --disable-programs --disable-doc --disable-network --enable-videotoolbox --enable-pic`.
Never `--enable-gpl` or `--enable-nonfree`. Build with `make -j`. Create the install `include/` directory at configure time so the imported targets' `INTERFACE_INCLUDE_DIRECTORIES` exist. Install prefix: `${CMAKE_BINARY_DIR}/_deps/ffmpeg-install`.

- [ ] **Step 1: Write the failing test**

```cpp
TEST_CASE("FFmpeg is the LGPL build") {
  REQUIRE(std::string_view(avcodec_license()).starts_with("LGPL"));
  REQUIRE(std::string_view(avformat_license()).starts_with("LGPL"));
  REQUIRE(std::string_view(avcodec_configuration()).find("--enable-gpl") == std::string_view::npos);
  REQUIRE(avcodec_find_decoder(AV_CODEC_ID_H264) != nullptr);
  REQUIRE(avcodec_find_encoder(AV_CODEC_ID_MPEG4) != nullptr);   // used by test fixtures
}
```

- [ ] **Step 2: Run, expect failure** — `ctest --preset debug -R LGPL` → build fails, `libavcodec/avcodec.h` not found.
- [ ] **Step 3: Implement** `cmake/FFmpeg.cmake`. First build takes several minutes.
- [ ] **Step 4: Run, expect pass** — `ctest --preset debug --output-on-failure` → all pass.
- [ ] **Step 5: Commit** — `git commit -m "build: LGPL-only FFmpeg n8.1.3 as shared libraries"`

---

### Task 2: Video decoder

**Files:**
- Create: `src/media/video_decoder.h`, `src/media/video_decoder.cpp`, `src/media/CMakeLists.txt`, `src/core/image.h`, `src/core/hash.h`, `src/core/hash.cpp`, `tests/media/synth_video.h`, `tests/media/synth_video.cpp`, `tests/media/test_video_decoder.cpp`, `tests/core/test_hash.cpp`
- Modify: `src/core/error.h/.cpp` (add `missing_chunk`, `cancelled`, `no_subject` + their `to_string`), `src/core/CMakeLists.txt` (link xxhash privately)

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  Result<std::string> hash_file(const std::filesystem::path& path);   // XXH64, 16 lowercase hex chars; streams 1 MiB blocks

  struct ImageView { const std::uint8_t* rgb; int width; int height; };   // core/image.h; RGB24, tightly packed
  struct VideoFrame { double time_s; int width; int height; std::vector<std::uint8_t> rgb;
                      ImageView view() const; };
  struct VideoInfo { int width; int height; double duration_s; std::string codec; int rotation_deg; };
  struct DecodeOptions { bool hardware = true; };
  class VideoDecoder {
  public:
    static Result<std::unique_ptr<VideoDecoder>> open(const std::filesystem::path& path, DecodeOptions opt = {});
    const VideoInfo& info() const;          // width/height after rotation
    Result<std::optional<VideoFrame>> next(); // nullopt at end of stream
    int gap_count() const;                  // corrupt packets skipped so far
    ~VideoDecoder();
  };
  }
  ```
  Rules: frame time = `best_effort_timestamp × stream time_base`, minus the first frame's time so the clip starts at 0. Packets the decoder rejects with `AVERROR_INVALIDDATA` are logged as a warning, counted in `gap_count()`, and skipped. Rotation comes from the stream's display matrix (`av_display_rotation_get`), rounded to 0/90/180/270, and is applied to the RGB output so frames are upright. `hardware = true` tries VideoToolbox and falls back to software with one `warn` log; hardware frames are transferred with `av_hwframe_transfer_data` before `sws_scale` to RGB24. Unreadable file or no video stream → `Errc::io` naming the file.

- Test helper `tests/media/synth_video.h`:
  ```cpp
  // Writes an MPEG-4 .mp4 with one solid-grey frame per time; frame i has grey level 20 + 20*i.
  void write_test_video(const std::filesystem::path& path, int width, int height,
                        std::span<const double> times_s, int rotation_deg = 0);
  ```
  Uses time base 1/1000 and, for a non-zero rotation, adds `AV_PKT_DATA_DISPLAYMATRIX` side data to the stream (`av_display_rotation_set` takes the counter-clockwise angle, so pass `-rotation_deg`).

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("hash_file is stable and 16 hex chars")            // same file twice equal; 1-byte change differs; missing file → io
TEST_CASE("decodes every frame with exact variable timestamps") {
  std::vector<double> t{0.0, 0.04, 0.1, 0.5, 0.52};
  write_test_video(tmp / "vfr.mp4", 64, 48, t);
  auto dec = VideoDecoder::open(tmp / "vfr.mp4", {.hardware = false}).value();
  // 5 frames; |time_s - t[i]| < 0.001; centre pixel grey ≈ 20+20i (±6); width 64, height 48
}
TEST_CASE("rotation metadata gives upright frames") {
  write_test_video(tmp / "rot.mp4", 64, 48, {{0.0, 0.04}}, 90);
  // info().rotation_deg == 90; info().width == 48, height == 64; each frame 48×64
}
TEST_CASE("corrupt packets become gaps, not failures") {
  // write 30 frames; overwrite 64 bytes with 0xFF at 60% of the file
  // every next() returns a value (never an error); frames decoded < 30 and > 0
}
TEST_CASE("hardware path decodes the same frame count")      // hardware=true: same 5 frames as software
TEST_CASE("missing file is io error naming the path")
TEST_CASE("a JPEG opens as a one-frame video")               // uses the model package's demo image, see Task 3; skip with SKIP() if CHAOS_DEMO_IMAGE missing
```

- [ ] **Step 2: Run, expect failure** (headers missing).
- [ ] **Step 3: Implement** `hash.cpp`, `video_decoder.cpp`, `synth_video.cpp`.
- [ ] **Step 4: Run, expect pass** under the debug preset with ASan/UBSan clean.
- [ ] **Step 5: Commit** — `git commit -m "media: FFmpeg video decoder with VFR times, rotation and gap handling"`

---

### Task 3: Pose estimator (YOLOX + RTMPose through ONNX Runtime)

**Files:**
- Create: `cmake/Models.cmake`, `src/pose2d/pose_types.h`, `src/pose2d/preprocess.h`, `src/pose2d/preprocess.cpp`, `src/pose2d/pose_estimator.h`, `src/pose2d/pose_estimator.cpp`, `src/pose2d/CMakeLists.txt`, `tests/pose2d/test_preprocess.cpp`, `tests/pose2d/test_pose_estimator.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Downloads (`cmake/Models.cmake`, `FetchContent` with `URL_HASH SHA256=`):**

| Name | URL | SHA-256 |
|---|---|---|
| onnxruntime | `https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/onnxruntime-osx-arm64-1.32.0.tgz` | `8ddca23f532b9d4fbb279ba9b08dab6c0ac94fdc9aec2eb44a1db7049216c043` |
| rtmpose | `https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmpose-m_simcc-body7_pt-body7-halpe26_700e-256x192-4d3e73dd_20230605.zip` | `55b81170e236040b59fc792ad0a8315301ac4c079a3bdb1095d838aad3088d18` |
| yolox | `https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/yolox_m_8xb8-300e_humanart-c2c7a14a.zip` | `a000224fd8ba283202bc62d4a5fcdfe353adb9f468777dbac1ea2ada2093adde` |

Each zip holds one folder with `end2end.onnx`; locate it with `file(GLOB_RECURSE)`. Define for tests and the app: `CHAOS_RTMPOSE_ONNX`, `CHAOS_YOLOX_ONNX`, `CHAOS_DEMO_IMAGE` (the yolox package's `output_pytorch.jpg`, 218×346, one skier, full body). Imported target `onnxruntime::onnxruntime` with the build-tree rpath.

**Interfaces:**
- Produces (`pose_types.h`, no ORT include):
  ```cpp
  namespace chaos {
  inline constexpr int kHalpeCount = 26;
  extern const std::array<std::string_view, 26> kHalpeNames;   // "nose","left_eye",…,"head","neck","hip",…,"right_heel"
  extern const std::array<std::int16_t, 26> kHalpeParents;     // tree rooted at 19 "hip" (-1)
  struct Keypoint { float x, y, score; };                       // source-image pixels
  struct Pose2D { std::array<Keypoint, 26> kp; std::array<float, 4> box; float box_score; };  // box = x1,y1,x2,y2
  using FrameDetections = std::vector<Pose2D>;                  // sorted by box_score, descending
  }
  ```
  Halpe-26 order: 0 nose, 1 left_eye, 2 right_eye, 3 left_ear, 4 right_ear, 5 left_shoulder, 6 right_shoulder, 7 left_elbow, 8 right_elbow, 9 left_wrist, 10 right_wrist, 11 left_hip, 12 right_hip, 13 left_knee, 14 right_knee, 15 left_ankle, 16 right_ankle, 17 head, 18 neck, 19 hip, 20 left_big_toe, 21 right_big_toe, 22 left_small_toe, 23 right_small_toe, 24 left_heel, 25 right_heel.
  Parents: hip(19)←root; 11,12←19; 13←11, 14←12; 15←13, 16←14; 24,20,22←15; 25,21,23←16; 18←19; 17←18; 0←18; 1,2←0; 3←1, 4←2; 5,6←18; 7←5, 8←6; 9←7, 10←8.

- Produces (`preprocess.h`, pure functions):
  ```cpp
  struct Letterbox { std::vector<float> chw; float ratio; };
  // 640×640, keep ratio, image at top-left, pad value 114, channel order **BGR**, no normalisation (YOLOX pipeline.json).
  Letterbox letterbox_bgr(ImageView img, int size = 640);
  struct CropBox { float cx, cy, w, h; };
  // bbox → centre/size with padding 1.25, then widen to aspect 192/256 (rtmlib bbox_xyxy2cs + top_down_affine).
  CropBox crop_box(const std::array<float, 4>& box_xyxy);
  // 192×256 bilinear affine crop, **RGB**, (v - mean) / std with mean {123.675,116.28,103.53}, std {58.395,57.12,57.375}; outside image = 0 before normalisation.
  std::vector<float> affine_crop_rgb(ImageView img, const CropBox& box);
  // SimCC: per joint argmax over x (384 bins) and y (512 bins), loc / 2.0 (split ratio),
  // x = loc_x / 192 * box.w + box.cx - box.w / 2 (same for y with 256, h);
  // score = mean(max_x, max_y); if score <= 0 the joint is (-1, -1).
  std::array<Keypoint, 26> decode_simcc(std::span<const float> simcc_x, std::span<const float> simcc_y, const CropBox& box);
  ```
- Produces (`pose_estimator.h`):
  ```cpp
  struct PoseModelPaths { std::filesystem::path detector, pose; };
  struct PoseOptions { bool coreml = true; float min_box_score = 0.5f; };
  class PoseEstimator {
  public:
    static Result<std::unique_ptr<PoseEstimator>> create(const PoseModelPaths& paths, PoseOptions opt = {});
    Result<FrameDetections> detect(ImageView img);   // detector dets [1,N,5] (x1,y1,x2,y2,score) in letterbox space ÷ ratio; labels [1,N]; keep label 0
    bool using_coreml() const;
  };
  }
  ```
  Model I/O: RTMPose input `input` [1,3,256,192] → `simcc_x` [1,26,384], `simcc_y` [1,26,512]. YOLOX input `input` [1,3,640,640] → `dets`, `labels`. Missing model file → `Errc::io` naming the path (checked before ORT). CoreML append failure → `warn` log, continue on CPU. All ORT exceptions are caught inside `pose_estimator.cpp` and returned as `Errc::invalid_argument` with the ORT message.

- [ ] **Step 1: Write the failing tests**

```cpp
// test_preprocess.cpp — no models needed
TEST_CASE("letterbox scales by the long side and pads with 114 in BGR") {
  // 4×2 image, pixel (0,0) = RGB(10,20,30): ratio == 160; chw[0] (B plane, 0,0) == 30, chw[640*640] (G) == 20;
  // pixel at row 400 (below the 320-row image) == 114 in all planes
}
TEST_CASE("crop_box pads 1.25 and fixes aspect 3:4") {
  auto b = crop_box({100, 100, 200, 400});   // w 100, h 300
  // cx 150, cy 250; h == 375; w == 375 * 192 / 256
}
TEST_CASE("affine_crop samples the box centre into the crop centre")  // image with one bright pixel at box centre → crop[(128*192)+96] is the brightest value
TEST_CASE("decode_simcc maps argmax bins back to image pixels") {
  // one-hot at x bin 192 and y bin 256 for joint 0 → (cx, cy) of the box; score of a one-hot (1,1) == 1
  // all-zero joint → (-1,-1)
}
// test_pose_estimator.cpp — needs the downloaded models
TEST_CASE("missing model file names the path")               // Errc::io, message contains the path
TEST_CASE("demo image: one person, full body inside the box") {
  // decode CHAOS_DEMO_IMAGE with VideoDecoder (one frame); detect with coreml=false
  // ≥1 detection; [0].box_score > 0.8; head(17).y < hip(19).y < left_ankle(15).y; ≥20 joints with score > 0.3
}
TEST_CASE("CPU detections are bit-identical across runs")     // detect twice, compare every float
TEST_CASE("CoreML result is close to CPU")                    // same image; each joint with score > 0.5 within 3 px
TEST_CASE("blank frame gives no detections")                  // 320×240 all grey → empty vector, not an error
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement** `Models.cmake`, `preprocess.cpp`, `pose_estimator.cpp`. One `Ort::Env` per estimator; sessions use `GraphOptimizationLevel::ORT_ENABLE_ALL` and 1 intra-op thread on the CPU path for determinism.
- [ ] **Step 4: Run, expect pass.** Note the CoreML compile time on first session creation in the ledger.
- [ ] **Step 5: Commit** — `git commit -m "pose2d: YOLOX + RTMPose Halpe-26 through ONNX Runtime with CoreML"`

---

### Task 4: Detection cache and subject tracking

**Files:**
- Create: `src/pose2d/detections_io.h`, `src/pose2d/detections_io.cpp`, `src/pose2d/subject_track.h`, `src/pose2d/subject_track.cpp`, `tests/pose2d/test_detections_io.cpp`, `tests/pose2d/test_subject_track.cpp`
- Modify: `src/pose2d/CMakeLists.txt` (these two files go in a separate `chaos_pose2d_data` library that links `chaos_codec` but not ORT, so `chaos_project` tests run without models)

**Interfaces:**
- Consumes: `write_container`/`parse_container` (Phase 0), `Pose2D`, `FrameDetections`
- Produces:
  ```cpp
  namespace chaos {
  struct DetectionCache { std::string source_hash; std::vector<double> times; std::vector<FrameDetections> frames; };
  std::vector<std::byte> encode_detections(const DetectionCache& cache);
  Result<DetectionCache> decode_detections(std::span<const std::byte> file);

  struct SubjectChoice { std::uint32_t frame; std::uint32_t index; };   // a detection the user picked
  // From the chosen detection, walk forward and backward picking the detection with the highest
  // IoU against the previous pick; IoU < 0.3 or no detections → nullopt for that frame (subject lost),
  // and the next frame is matched against the last found box.
  std::vector<std::optional<Pose2D>> track_subject(std::span<const FrameDetections> frames, SubjectChoice choice);
  // Frame and index of the first frame that has any detection; Errc::no_subject if none.
  // Errc::invalid_argument with the person count when that frame has more than one, so the UI asks.
  Result<SubjectChoice> auto_subject(std::span<const FrameDetections> frames);
  }
  ```
  Cache file = container with one critical chunk `DETS`: u16 version 0, u16 joints (26), 16-byte source hash string, u32 frame count, then per frame: f64 time, u16 person count, per person 4×f32 box, f32 box_score, 26×3 f32. Decode bounds-checks every count against the payload size (`Errc::out_of_range`); wrong joint count → `invalid_argument`; missing `DETS` → `missing_chunk`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("detections round-trip bit-exactly")                // 3 frames with 0, 1, 2 persons
TEST_CASE("inflated person count is out_of_range")            // edit count, rebuild container so the hash is valid
TEST_CASE("missing DETS chunk is missing_chunk")
TEST_CASE("track follows the chosen person by IoU")           // two persons swap list order between frames; track keeps the same box
TEST_CASE("subject leaving the frame gives nullopt, then is re-found") // frames: A, none, A' (IoU 0.6 to A) → [A, nullopt, A']
TEST_CASE("tracking works backwards from a mid-clip choice")
TEST_CASE("auto_subject: none → no_subject; two people → invalid_argument naming 2; one → that one")
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run, expect pass.**
- [ ] **Step 5: Commit** — `git commit -m "pose2d: detection cache format and IoU subject tracking"`

---

### Task 5: Naive lift

**Files:**
- Create: `src/core/math.h`, `src/solve/naive_lift.h`, `src/solve/naive_lift.cpp`, `src/solve/CMakeLists.txt`, `tests/solve/test_naive_lift.cpp`

**Interfaces:**
- Consumes: `Pose2D`, `kHalpeCount` (from `pose_types.h`; `chaos_solve` links `chaos_pose2d_data`, never ORT)
- Produces:
  ```cpp
  namespace chaos {
  struct Vec3 { float x, y, z; };   // core/math.h
  struct LiftedClip {
    std::vector<double> times;
    std::vector<std::array<Vec3, 26>> joints;       // metres, Y up, Z = 0 in phase 1
    std::vector<std::array<float, 26>> confidence;  // 0 where the joint or the whole frame was missing
  };
  // shortcut: orthographic, Z = 0; Taylor lift replaces this in phase 2.
  Result<LiftedClip> naive_lift(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                                float subject_height_m = 1.75f, float min_score = 0.3f);
  }
  ```
  Algorithm: pixel height per frame = max(left_heel.y, right_heel.y) − head.y over frames where head (17) and both heels (24, 25) score ≥ `min_score`; scale `s` = height ÷ median pixel height. Ground line `g` = median over the same frames of max(heel y). Origin `x0` = hip (19) x of the first valid frame. Joint → `X = (x − x0)·s`, `Y = (g − y)·s`, `Z = 0`. Joint score < `min_score` → keep its position, confidence 0. Frame with no subject → copy the previous frame's joints (or the next valid frame's, for leading gaps) with confidence 0. No frame usable for scale → `Errc::no_subject`. `subject_height_m` outside (0.5, 2.5) → `invalid_argument`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("standing figure is scaled to subject height") {
  // head y=100, heels y=450 every frame, hip x=300 → head Y ≈ 1.75, heel Y ≈ 0, hip X == 0, all Z == 0
}
TEST_CASE("missing middle frame carries the previous pose with confidence 0")
TEST_CASE("leading missing frames take the first valid pose")
TEST_CASE("low-score joint keeps position, confidence 0")
TEST_CASE("all frames missing is no_subject")
TEST_CASE("height 3.0 is invalid_argument")
TEST_CASE("same input gives bit-identical output")
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run, expect pass.**
- [ ] **Step 5: Commit** — `git commit -m "solve: naive orthographic lift scaled to subject height"`

---

### Task 6: `.chaos` v0 clip payloads

**Files:**
- Create: `src/codec/clip_v0.h`, `src/codec/clip_v0.cpp`, `tests/codec/test_clip_v0.cpp`
- Modify: `src/codec/CMakeLists.txt`, `fuzz/fuzz_container.cpp` (also call `decode_clip_v0` on every input), `docs/format/chaos-container.md` (a "v0 payloads (development only)" section with the layouts below)

**Interfaces:**
- Consumes: container API, `Errc::missing_chunk`
- Produces:
  ```cpp
  namespace chaos {
  struct ClipV0 {
    std::vector<std::string> joint_names;
    std::vector<std::int16_t> parents;     // -1 = root
    std::vector<double> times;             // seconds
    std::vector<float> positions;          // frame-major: [frame][joint][xyz]
    std::vector<float> confidence;         // [frame][joint]
    std::string meta;                      // "key=value\n" lines
  };
  Result<std::vector<std::byte>> encode_clip_v0(const ClipV0& clip);   // invalid_argument on inconsistent sizes
  Result<ClipV0> decode_clip_v0(std::span<const std::byte> file);
  }
  ```
  `codec` still depends only on `core`; joint names come from the caller.

Payloads (little-endian):
- `SKEL` (critical): u16 version 0, u16 joint count J, then per joint: i16 parent, u8 name length, name bytes.
- `SEGM` (critical): u16 codec version 0, u16 J, u32 frame count F, F × f64 times, F×J×3 f32 positions, F×J f32 confidence.
- `META` (ancillary): UTF-8 text.

Decode: SKEL or SEGM absent → `missing_chunk`; version ≠ 0 → `unsupported_version`; any read past a payload's end → `out_of_range`; SEGM J ≠ SKEL J, or a parent ≥ J or parent ≥ own index → `invalid_argument`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("clip round-trips bit-exactly, including NaN payload bits")
TEST_CASE("encoding is deterministic")
TEST_CASE("SEGM frame count larger than payload is out_of_range")   // hand-built container, valid hash
TEST_CASE("joint count mismatch is invalid_argument")
TEST_CASE("missing SEGM is missing_chunk")
TEST_CASE("codec version 1 is unsupported_version")
TEST_CASE("mismatched vector sizes refuse to encode")
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement**; extend the fuzz target; run it 60 s (`fuzz` preset) → no crash.
- [ ] **Step 4: Run tests, expect pass.**
- [ ] **Step 5: Commit** — `git commit -m "codec: .chaos v0 clip payloads (positions, dev only)"`

---

### Task 7: Project folder and session commands

**Files:**
- Create: `src/project/session.h`, `src/project/session.cpp`, `src/project/project.h`, `src/project/project.cpp`, `src/project/CMakeLists.txt`, `tests/project/test_session.cpp`, `tests/project/test_project.cpp`

**Interfaces:**
- Consumes: `CommandStack`, `CommandRegistry`, `write_file_atomic`, `read_file`, `hash_file`, `DetectionCache`, `encode/decode_detections`, `SubjectChoice`
- Produces:
  ```cpp
  namespace chaos {
  struct SessionModel { float subject_height_m = 1.75f; std::optional<SubjectChoice> subject; };
  // Commands "set_subject_height" (params "1.82") and "select_subject" (params "<frame> <index>").
  std::unique_ptr<Command> make_set_subject_height(SessionModel& m, float metres);
  std::unique_ptr<Command> make_select_subject(SessionModel& m, SubjectChoice c);
  CommandRegistry make_session_registry(SessionModel& m);

  class Project {
  public:
    static Result<std::unique_ptr<Project>> create(const std::filesystem::path& dir, const std::filesystem::path& source);
    static Result<std::unique_ptr<Project>> open(const std::filesystem::path& dir);
    Result<void> save();                                   // manifest + command log, atomic
    Result<void> store_detections(const DetectionCache& cache);
    const std::optional<DetectionCache>& detections() const;   // nullopt if absent or stale
    bool detections_stale() const;                        // cache hash ≠ current source hash
    bool source_missing() const;
    const std::filesystem::path& dir() const;
    const std::filesystem::path& source() const;
    const std::string& source_hash() const;               // hash at create/open time
    SessionModel& session();
    CommandStack& commands();
    std::filesystem::path export_path(std::string_view name) const;   // <dir>/exports/<name>.chaos
  };
  }
  ```
  Layout: `<dir>/project.chaosproj` (lines `key\tvalue`: `format\t1`, `source\t<absolute path>`, `source_hash\t<hex>`), `<dir>/detections.bin`, `<dir>/commands.log` (one log line per line), `<dir>/exports/`. `create`: `dir` must not exist or be empty (else `invalid_argument`); source must hash (`io` otherwise). `open`: parse manifest (unknown keys ignored, missing `source` → `invalid_argument`), rehash the source (missing → `source_missing()` true and a warning, project still opens), load the cache, mark stale on hash mismatch and log a warning, replay `commands.log` into the session through `make_session_registry`. Project is non-movable (commands hold `SessionModel&`), hence `unique_ptr`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("session commands undo and replay")                 // set height 1.82 → undo → 1.75; select (3,1) logged as "exec\tselect_subject\t3 1"
TEST_CASE("bad session params are invalid_argument")          // "abc", "1.82x", "3" for select
TEST_CASE("create, save, open restores session and cache") {
  // create with a source file; set height 1.9; select (0,0); store_detections; save; open → height 1.9, subject (0,0), detections equal, not stale
}
TEST_CASE("create refuses a non-empty directory")
TEST_CASE("changed source marks detections stale") {
  // create, store cache, save; append a byte to the source; open → detections_stale() true, detections() nullopt
}
TEST_CASE("moved source opens with source_missing")
TEST_CASE("corrupt commands.log fails open with the line's error")
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run, expect pass.**
- [ ] **Step 5: Commit** — `git commit -m "project: project folder, detection cache, session commands"`

---

### Task 8: Analysis job and headless bake

**Files:**
- Create: `src/project/analyze.h`, `src/project/analyze.cpp`, `tests/project/test_analyze.cpp`
- Modify: `src/project/CMakeLists.txt` (`chaos_project_analyze` links media, pose2d, solve, codec), `src/app/main.cpp` (`--bake`), `tests/CMakeLists.txt` (CTest `bake_demo`)

**Interfaces:**
- Consumes: `VideoDecoder`, `PoseEstimator`, `track_subject`, `naive_lift`, `encode_clip_v0`, `Project`
- Produces:
  ```cpp
  namespace chaos {
  struct Progress { std::atomic<float> fraction{0}; std::atomic<bool> cancel{false}; };
  // Decodes and detects every frame. Checks cancel between frames → Errc::cancelled, cache untouched.
  Result<DetectionCache> analyze_video(const std::filesystem::path& video, const std::string& source_hash,
                                       PoseEstimator& pose, Progress& progress);
  // track (session subject, else auto_subject) → naive_lift(session height) → ClipV0 with kHalpe names/parents,
  // META "tool=chaos-engine 0.1\nsource_hash=<hex>\nsubject_height=<m>\n".
  Result<ClipV0> bake_clip(const DetectionCache& cache, const SessionModel& session);
  }
  ```
  `chaos_app --bake <video> <project_dir> <out.chaos> [--subject <index>] [--height <m>]`: create or open the project; reuse fresh cached detections, else analyse and store them; apply `--subject`/`--height` as session commands; bake; `write_file_atomic`; read back and `decode_clip_v0`; print `frames: F joints: J` and exit 0. Any error → `error: <code>: <message>` on stderr, exit 1. `--bake` without models → error naming the path.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("analyze synthetic clip: every frame, no people")   // 10-frame synth video → 10 frames, all empty, times match
TEST_CASE("cancel stops within one frame and returns cancelled") // cancel set before start → cancelled, fraction < 1
TEST_CASE("bake with no subject anywhere is no_subject")
TEST_CASE("bake is deterministic")                             // same cache + session → identical encode bytes
```
CTest `bake_demo`: `chaos_app --bake ${CHAOS_DEMO_IMAGE} <build>/bake_demo_proj <build>/bake_demo.chaos`, PASS_REGULAR_EXPRESSION `frames: 1 joints: 26` (delete the project dir first with a CTest FIXTURES_SETUP step).

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run, expect pass**; run `--bake` twice on the demo and `cmp` the two `.chaos` files → identical. Second run must print that it reused the cache.
- [ ] **Step 5: Commit** — `git commit -m "project: analysis job, bake, and headless --bake mode"`

---

### Task 9: Orbit camera and skeleton line renderer

**Files:**
- Create: `src/app/orbit_camera.h`, `src/app/orbit_camera.cpp`, `src/app/skeleton_renderer.h`, `src/app/skeleton_renderer.cpp`, `src/app/shaders/lines.vert`, `src/app/shaders/lines.frag`, `tests/app/test_orbit_camera.cpp`
- Modify: `src/app/CMakeLists.txt` (split `chaos_app_lib` from `main.cpp` so tests can link it; compile shaders with `glslc --target-env=vulkan1.3 -O` into `${CMAKE_CURRENT_BINARY_DIR}/shaders/*.spv`, embedded as `uint32_t` arrays through a generated header), `src/app/vk_context.h` (expose `extent()` and `frame_index()`)

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  using Mat4 = std::array<float, 16>;   // column-major
  struct OrbitCamera {
    Vec3 target{0, 0.9f, 0}; float yaw = 0, pitch = 0.2f, distance = 4.0f, fov_y = 1.0472f;   // 60°
    Mat4 view_proj(float aspect) const;   // right-handed, Y up; Vulkan clip: y down, depth 0..1, near 0.05, far 100
    void orbit(float dx, float dy);       // radians; pitch clamped to ±1.5
    void zoom(float factor);              // distance clamped to [0.5, 50]
  };
  struct LineVertex { float x, y, z; std::uint32_t rgba; };
  class SkeletonRenderer {
  public:
    static Result<std::unique_ptr<SkeletonRenderer>> create(const VkContext& vk, std::uint32_t max_vertices = 4096);
    void set_lines(std::span<const LineVertex> vertices);     // copies into this frame-in-flight's host-visible buffer
    void record(VkCommandBuffer cmd, VkExtent2D extent, const Mat4& view_proj);   // dynamic viewport/scissor, LINE_LIST
    ~SkeletonRenderer();   // waits idle first
  };
  // Builds bone lines (child→parent, colour by confidence: green ≥ 0.5, amber > 0, red 0) plus a 10×10 m ground grid.
  std::vector<LineVertex> skeleton_lines(std::span<const Vec3> joints, std::span<const float> confidence,
                                         std::span<const std::int16_t> parents);
  }
  ```
  Pipeline: dynamic rendering with the swapchain format, no depth, line width 1, push constant `mat4 view_proj`, vertex input `vec3` + `unorm8×4` colour. Buffers: one host-visible, host-coherent `VkBuffer` per frame in flight (`shortcut: plain vkAllocateMemory, switch to VMA when buffers multiply`). `VkContext` exposes `frame_index()` so the renderer writes the buffer the GPU is not reading.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("camera target projects to the screen centre")      // clip x/w, y/w ≈ 0; 0 < z/w < 1
TEST_CASE("a point above the target is in the top half")      // Vulkan: ndc y < 0
TEST_CASE("orbit clamps pitch and zoom clamps distance")
TEST_CASE("skeleton_lines makes two vertices per non-root bone plus the grid") // 26 joints, 1 root → 50 + 44 grid vertices; root has no line
TEST_CASE("confidence picks the line colour")
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement**, then draw a static T-pose of 26 joints in `main.cpp` to check visually.
- [ ] **Step 4: Run tests, expect pass**; run the app on MoltenVK and KosmicKrisp for 5 s each → no validation errors.
- [ ] **Step 5: Commit** — `git commit -m "app: orbit camera and Vulkan skeleton line renderer"`

---

### Task 10: Viewer UI: open, analyse, pick subject, play, export, re-open

**Files:**
- Create: `src/app/ui/app_model.h`, `src/app/ui/app_controller.h`, `src/app/ui/app_controller.cpp`, `src/app/ui/panels.h`, `src/app/ui/panels.cpp`, `tests/app/test_app_controller.cpp`
- Modify: `src/app/main.cpp` (thin: window, contexts, loop calls `panels.draw(model, controller)`)

**Interfaces:**
- Consumes: everything above
- Produces:
  ```cpp
  namespace chaos {
  struct Playback { double time_s = 0; bool playing = false; float speed = 1.0f; };
  struct AppModel {
    std::unique_ptr<Project> project;
    std::optional<ClipV0> clip;              // what the viewport shows
    Playback playback;
    std::string status;                       // last message for the status bar
    std::atomic<bool> busy{false};
    Progress progress;
  };
  class AppController {
  public:
    AppController(AppModel& model, PoseModelPaths models);
    void new_project(const std::filesystem::path& dir, const std::filesystem::path& video);
    void open_project(const std::filesystem::path& dir);
    void start_analysis();                    // worker thread; on success stores cache, then bakes
    void cancel_analysis();
    void select_subject(SubjectChoice c);     // command, then re-bake
    void set_subject_height(float metres);    // command, then re-bake
    void undo(); void redo();
    void export_clip(std::string_view name);  // write_file_atomic to project export_path
    void open_chaos(const std::filesystem::path& file);   // decode_clip_v0 into model.clip
    void tick(double dt_s);                   // advances playback, joins a finished worker, applies its result
    ~AppController();                         // sets cancel and joins the worker
  };
  // Frame index for time t: last frame with time ≤ t (no interpolation in phase 1).
  std::size_t frame_at(std::span<const double> times, double t);
  }
  ```
  Worker results reach the model only through `tick()` on the main thread (a mutex-protected slot), so ImGui never reads half-written state. Every failure becomes `model.status` text; nothing throws. Panels: Project (paths, New/Open, Analyse, Cancel, progress bar), Subject (person list on the first frame with people when there are several; height slider), Playback (play/pause, scrub, speed), Export (name, Export, Open .chaos), Status bar. Viewport: left-drag orbits, wheel zooms (when ImGui does not want the mouse).

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("frame_at picks the last frame at or before t")    // times {0,0.1,0.3}: t=-1→0, 0.05→0, 0.3→2, 9→2
TEST_CASE("controller bakes, exports and re-opens identically") {
  // headless: new_project on the demo image; start_analysis; tick until !busy; export_clip("a");
  // open_chaos(export_path("a")) → clip equal to the baked one; status has no "error"
}
TEST_CASE("destroying the controller mid-analysis joins cleanly") // start on a 300-frame synth video, destroy immediately → no hang, no cache written
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run tests, expect pass**; manual check with a real 10 s clip of one person standing still and moving their arms: analyse, play, scrub, export, re-open the export, close mid-analysis. No validation errors.
- [ ] **Step 5: Commit** — `git commit -m "app: vertical slice UI from video to .chaos playback"`

---

## Phase 1 done when

- `ctest --preset debug` passes from a clean build (downloads included); `bake_demo` passes; the fuzz preset still builds and runs 60 s clean.
- A real 10 s static-camera clip of one person: analysed, plays as a skeleton, exports, re-opens, and the re-opened file plays identically (spec §15: "A 10 s static clip plays as a skeleton and round-trips").
- Re-opening the project does not re-run inference.
