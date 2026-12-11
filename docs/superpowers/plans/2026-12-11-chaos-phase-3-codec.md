# Chaos Engine Phase 3 (Codec v1) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the raw-float `.chaos` v0 payloads with codec v1, a lossy animation codec. Its object-space error stays at or below 0.01 cm. ACL serves as the size reference, and the reader is fuzzed.

**Architecture:**
- The codec lives in `src/codec`. It links only `chaos_core`.
- The in-memory clip (`ClipV0`, renamed `Clip`) keeps its fields.
- Encoding steps:
  1. Classify each track as default, constant or animated. Default and constant values go to `TRAK`.
  2. Split animated tracks into 16-frame segments. Range-reduce each segment.
  3. Pick a bit rate per track per segment from {0, 3–16, 23}. A greedy pass walks bones leaves-to-root and checks against an object-space virtual-vertex error.
  4. Bit-pack the samples into `SEGM`.
  5. The encoder decodes its own output and refuses to return a file that breaks the error bound.
- Confidence moves to a new ancillary `CONF` chunk as u8.
- A bench tool compares size and error with ACL on CMU BVH clips and on our own baked projects. It is an opt-in build.

**Tech Stack:** C++23, Catch2, libFuzzer (Homebrew LLVM). The bench only, behind `CHAOS_CODEC_BENCH`: ACL v2.1.0 (MIT) with its pinned RTM submodule.

**Spec:** `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` §10 (format, codec), §13 (testing), §15 (phase 3 gate: "0.01 cm met on CMU and own clips").

## Global Constraints

- "Uniform sampling at the bake rate." "Segments of ~16 samples, range-reduced per segment."
- "Variable bit rate per track per segment (0, 3–16, 23 bits), chosen greedily leaves-to-root against object-space virtual-vertex error ≤ 0.01 cm."
- "Version policy: v0 is development-only; files from it are re-baked from their projects, not supported by readers. From codec v1 on, every reader decodes every released codec version."
- "Layout keeps per-segment random access."
- "Little-endian throughout. Payloads 16-byte aligned and padded." Container rules (`docs/format/chaos-container.md`) are unchanged.
- "Reader validates every offset and length against file size, and every hash, before use."
- "Golden files: writer output compared byte-for-byte; determinism test runs the pipeline twice and compares."
- "Fuzzing: libFuzzer (Homebrew LLVM) on the `.chaos` reader ..., seeded with goldens."
- All module boundaries return `Result<T>` (`std::expected<T, chaos::Error>`). No exceptions cross a module boundary.
- Owner rules: no `git add`/`commit`/`push` unless asked. Single-purpose functions. MVC split in the app. Run ctest serially (`-j8` loses the Metal compiler service).

## Owner decisions needed before Task 7

- **D1 – ACL download.** The bench fetches ACL v2.1.0 from github.com/nfrechette/acl with FetchContent, including the RTM submodule (MIT). It is only fetched when `-DCHAOS_CODEC_BENCH=ON`.
- **D2 – CMU clips.** The owner places about 5 CMU BVH clips in `SampleTests/CMU/` (git-ignored, not committed): walk, run, jump, dance, fight, from the cgspeed BVH conversion. CMU's terms: free for research and commercial use.
- **D3 – Confidence storage.** Confidence goes into an ancillary `CONF` chunk as u8 (value × 255, rounded). It is not codec-compressed and is not counted in the ACL comparison.

## Codec decisions (calls made here; recorded in spec §10.3 by Task 6)

- **Error settings** match ACL's defaults, in metres: `max_error_m = 0.0001` (0.01 cm), `shell_m = 0.03`.
  - Each bone has three virtual vertices at (shell, 0, 0), (0, shell, 0) and (0, 0, shell) in bone space.
  - A bone's error is the largest object-space distance between the raw and decoded positions of those vertices.
- **Tracks:** one rotation track per bone, plus one translation track for `Clip::root`, which belongs to bone 0.
  - Rotations are stored as x, y, z with the sign chosen so w ≥ 0.
  - w is rebuilt as `sqrt(max(0, 1 − x² − y² − z²))`.
- **Classification:** test each track against its own value at frame 0.
  - A track is constant if every frame's deviation from that value, times `reach`, is ≤ 0.1 × `max_error_m`.
    - For rotations, deviation is the angle in radians. For the root translation, it is the distance in metres with `reach` = 1.
    - A bone's `reach` is `shell_m` plus the longest chain of bind offsets from that bone down to any descendant.
  - A constant track is "default" when its value also equals the identity rotation (or zero translation) under the same test.
  - Constant values are stored as f32 x, y, z.
- **Segments:** frames [16k, min(16k + 16, F)). The last segment may be shorter.
- **Ranges:**
  - Clip range: per animated track component, f32 min and f32 extent.
  - Segment range: per component, u8 min and u8 extent within the clip range. Round min down and extent up, so every sample lies inside the range.
- **Bit-rate ladder:** index 0..15 maps to bits {0, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 23}. Indices are stored as 4 bits, two per byte, low nibble first.
  - At 0 bits, the segment's value is stored as 3 × u16 within the clip range, and there are no samples.
  - At 23 bits, samples are quantized within the clip range; the segment range is not used.
  - Every other rate quantizes within the segment range: `q = round(t · (2^b − 1))`, where `t` is the value normalized to that range.
- **Greedy selection**, per segment:
  1. Each animated track starts at the lowest rate whose own error is ≤ `max_error_m`. That error is measured with only this track lossy and every other track raw.
  2. For each bone, from the last index down to 0: while the bone's error (all tracks lossy, worst frame in the segment) is > `max_error_m`, bump one track one step up the ladder.
     - Candidates are the animated tracks on the bone's chain to its root, plus the root translation, that are not yet at 23 bits.
     - Pick the one whose bump lowers this bone's error the most. On a tie, pick the track nearest the bone.
     - If no candidate is left, stop.
  3. Final pass: decode the whole clip. If any bone in a segment still exceeds `max_error_m`, set every track on its chain to 23 bits in that segment.
     - If it still fails, `encode_clip` returns `Errc::internal`.
- **Limits checked before any allocation:** frames ≤ 2²⁴; bones 1..1024.

## Review Focus

1. **Clips of 1 frame, 15 frames, 16 frames and 17 frames:** they round-trip within the error bound. Covered by the Task 4 test "short and ragged clips round-trip".
2. **A rotation that passes through w = 0** (a 180° sweep): decodes within the bound despite the sign switch. Covered by the Task 5 test "a half-turn sweep stays within 0.01 cm".
3. **A hostile `SEGM`** (offsets past the payload, a frame count of 2³¹, a segment count that does not match): fails with an error, without allocating gigabytes. Covered by the Task 4 test "hostile SEGM fields are rejected before allocation".
4. **A skeleton with two roots:** round-trips; the second root's translation stays at its bind offset. Covered by the Task 5 test "a two-root forest stays within 0.01 cm".
5. **A root that travels 50 m:** the large clip range still meets the bound. Covered by the Task 5 test "a root travelling 50 m stays within 0.01 cm".

---

## File structure

| File | Responsibility |
|---|---|
| `src/codec/clip.h` | `struct Clip` (the renamed `ClipV0`), `validate_clip` |
| `src/codec/quantize.h/.cpp` | Bit-rate ladder, range quantization, sample quantize/dequantize, bit writer/reader |
| `src/codec/error_metric.h/.cpp` | Object-space FK for any forest, `bone_errors` |
| `src/codec/clip_codec.h/.cpp` | `encode_clip` / `decode_clip` (v1): chunk layout, classification, greedy rates |
| `src/codec/clip_v0.*` | Deleted in Task 6 |
| `tools/codec_bench/` | BVH loader, ACL comparison, report (opt-in) |
| `fuzz/fuzz_container.cpp` | Decodes with `decode_clip`; corpus gains the v1 golden |
| `docs/format/chaos-container.md` | "v1 payloads" replaces "v0 payloads" |

---

### Task 1: Rename `ClipV0` to `Clip`

**Files:** Create `src/codec/clip.h` (struct moved out of `clip_v0.h`; `clip_v0.h` includes it). Modify every user listed by `grep -rln ClipV0 src tests fuzz`.

**Interfaces produced:** `struct chaos::Clip` with the same fields and `frames()` as `ClipV0`. `Result<void> validate_clip(const Clip&)` holds the value and size checks now inside `clip_v0.cpp`: finite values, unit quaternions within 1e-3, a valid forest, and sizes `rotations = confidence = F·B`, `contacts = F`, `offsets = parents = names = B`.

- [ ] Rename the type, and move the checks into `validate_clip` in `clip.h`/`clip_v0.cpp`. No behaviour change.
- [ ] Run: `cmake --build --preset debug && ctest --preset debug`. Expected: all tests pass (194).
- [ ] Commit: `refactor: rename ClipV0 to Clip`.

### Task 2: Quantization and bit packing

**Files:** Create `src/codec/quantize.h/.cpp`. Test `tests/codec/test_quantize.cpp`.

**Interfaces produced:**
- `inline constexpr std::array<std::uint8_t, 16> kBitRates{0,3,4,5,6,7,8,9,10,11,12,13,14,15,16,23};`
- `struct Range { float min, extent; };`
- `std::uint8_t quantize_range_min(float v, Range clip)` rounds down. `std::uint8_t quantize_range_extent(float max, float seg_min, Range clip)` rounds up. `Range segment_range(std::uint8_t min_q, std::uint8_t ext_q, Range clip)` rebuilds the segment range.
- `std::uint32_t quantize(float v, Range r, int bits)` and `float dequantize(std::uint32_t q, Range r, int bits)`, for bits 1..23. An extent of 0 dequantizes to `min`.
- `class BitWriter { void put(std::uint32_t v, int bits); std::vector<std::byte> take(); }`. Bits are packed least-significant first.
- `class BitReader { BitReader(std::span<const std::byte>); std::optional<std::uint32_t> get(int bits); }`. It returns nullopt past the end.

- [ ] Write the failing tests:
  - "segment ranges contain every sample": 1,000 random samples in a random clip range give a segment range r with r.min ≤ sample min and r.min + r.extent ≥ sample max.
  - "quantize error is at most half a step": for bits in {3, 8, 16, 23}, |dequantize(quantize(v)) − v| ≤ extent / (2^bits − 1) / 2 + 1e-7.
  - "bits round-trip through the packer": 200 random (value, bits) pairs come back equal, then the next `get` returns nullopt.
- [ ] Run `./build/debug/tests/chaos_tests "[quantize]"`. Expected: FAIL (missing header). Implement, then run again. Expected: PASS.
- [ ] Commit: `feat(codec): quantization and bit packing`.

### Task 3: Object-space error metric

**Files:** Create `src/codec/error_metric.h/.cpp`. Test `tests/codec/test_error_metric.cpp`.

**Interfaces produced:**
- `struct Xform { Quat r; Vec3 t; };` and `std::vector<Xform> object_space(std::span<const std::int16_t> parents, std::span<const Vec3> offsets, Vec3 root, std::span<const Quat> local)`.
  - Bone 0's translation is `root`. Any other root's translation is its offset.
- `void bone_errors(const Clip& raw, std::span<const Vec3> root_lossy, std::span<const Quat> rot_lossy, size_t first, size_t count, float shell_m, std::span<float> out_max_per_bone)`. It fills each bone's worst vertex error over frames [first, first + count).
- `std::vector<float> bone_reach(std::span<const std::int16_t> parents, std::span<const Vec3> offsets, float shell_m)`.

- [ ] Write the failing tests:
  - "identical poses give zero error".
  - "a root turn moves a leaf by its chord": a chain of 3 bones, each offset 0.5 m along x; the root is turned 0.001 rad about z. The leaf's error is within 1e-6 of 2·sin(0.0005)·(1.0 + 0.03).
  - "root translation error passes to every bone".
  - "reach is shell plus the longest chain below".
- [ ] Run, expect FAIL; implement; run, expect PASS.
- [ ] Commit: `feat(codec): object-space virtual-vertex error`.

### Task 4: Codec v1 layout, encoder at 23 bits, decoder

**Files:** Create `src/codec/clip_codec.h/.cpp`. Test `tests/codec/test_clip_codec.cpp`. Modify `src/codec/CMakeLists.txt` and `tests/CMakeLists.txt`.

**Interfaces produced:**
- `struct CodecSettings { float max_error_m = 0.0001f; float shell_m = 0.03f; bool force_max_bits = false; };` (`force_max_bits`: every animated track at 23 bits; the size baseline in Task 5)
- `Result<std::vector<std::byte>> encode_clip(const Clip&, const CodecSettings& = {});`
- `Result<Clip> decode_clip(std::span<const std::byte> file);`
- `inline constexpr std::uint16_t kSegmCodecV1 = 1;`

Payloads, little-endian:
- `SKEL` is unchanged: layout 1.
- `TRAK`:
  - u16 layout = 1, u16 bones B.
  - Then B + 1 entries: one per bone rotation, then the root translation. Each entry is a u8 class (0 default, 1 constant, 2 animated); a constant entry adds 3 × f32.
- `SEGM`:
  - u16 codec = 1, u32 frames F, f64 rate, f64 start, u16 animated track count A, u16 segment count S = ceil(F / 16).
  - A × 6 × f32 clip ranges (min, extent for x, y, z).
  - S × u32 segment offsets, counted from the start of segment data.
  - Then each segment: ceil(A / 2) bytes of rate nibbles.
    - Per track at a rate other than 0 or 23: 6 × u8 segment range.
    - Per track at rate 0: 3 × u16 values.
    - Then the bit-packed samples, track-major and frame-minor, padded to a byte.
- `CONF` (ancillary): u32 F, u16 B, F·B × u8.
- `CNTC` and `META` are unchanged.

In this task, `encode_clip` sets every animated track to rate index 15 (23 bits). Task 5 replaces that with the greedy choice.

- [ ] Write the failing tests:
  - "codec v1 round-trips a synthetic walk within 0.01 cm": a 22-bone clip of 90 frames built from sines. Every bone's error from `bone_errors` is ≤ 1e-4. Names, parents, offsets, rate, start, contacts and meta are equal. Confidence is within 1/510.
  - "short and ragged clips round-trip": F = 1, 15, 16 and 17, each within 1e-4.
  - "constant and default tracks go to TRAK": a clip where only bone 3 moves gives exactly 1 animated track.
  - "encoding is deterministic": two runs give equal bytes.
  - "hostile SEGM fields are rejected before allocation":
    - F = 2³¹ gives `out_of_range`.
    - A segment offset past the payload gives `out_of_range`.
    - S ≠ ceil(F / 16) gives `invalid_argument`.
    - Rate data cut short gives `out_of_range`.
  - "a v0 file is unsupported_version": SEGM codec 0 gives `Errc::unsupported_version`, with "re-bake" in the message.
  - "a non-unit quaternion refuses to encode": `invalid_argument`.
- [ ] Run, expect FAIL; implement; run, expect PASS.
- [ ] Commit: `feat(codec): v1 layout with track classes and segmented samples`.

### Task 5: Greedy bit-rate selection

**Files:** Modify `src/codec/clip_codec.cpp`. Test `tests/codec/test_clip_codec.cpp`.

**Interfaces:** No new public names. Rates are chosen as described in "Codec decisions → Greedy selection".

- [ ] Write the failing tests:
  - "greedy rates shrink a walk to under 40% of the 23-bit size": compare `encode_clip` output size with a 23-bit-only baseline. Baseline: `encode_clip(c, {.force_max_bits = true})`.
  - "a half-turn sweep stays within 0.01 cm": bone 5 turns 0 → 180° about y over 60 frames.
  - "a two-root forest stays within 0.01 cm".
  - "a root travelling 50 m stays within 0.01 cm".
  - "every bone stays within 0.01 cm on all synthetic clips" reruns the Task 4 clips with greedy rates.
- [ ] Run, expect FAIL (size test); implement; run, expect PASS.
- [ ] Commit: `feat(codec): greedy leaves-to-root bit rates against 0.01 cm`.

### Task 6: Switch the engine to v1 and drop v0

**Files:**
- Delete `src/codec/clip_v0.cpp/.h` and `tests/codec/test_clip_v0.cpp`.
- Modify `src/app/bake_cli.cpp`, `src/app/ui/app_controller.cpp` and every `#include "codec/clip_v0.h"`.
- Modify `fuzz/fuzz_container.cpp`.
- Create `tests/codec/golden/clip_v1.chaos` and `fuzz/corpus/clip_v1.chaos`.
- Docs: `docs/format/chaos-container.md`, spec §10.3 and §16, `docs/PROJECT_STATUS.md`.

- [ ] Write the failing test "v1 golden decodes and re-encodes byte-for-byte". It uses a 4-bone, 20-frame fixed synthetic clip built in the test. The writer output must equal `golden/clip_v1.chaos`, and decoding the golden must be within 1e-4 of the clip. Generate the golden once with the test's `CHAOS_WRITE_GOLDEN=1` env path. After that, the file is the reference forever.
- [ ] Replace `encode_clip_v0`/`decode_clip_v0` with `encode_clip`/`decode_clip` in bake, the app (open/save) and fuzz. Opening a v0 file in the app shows the decoder's "re-bake" error in the status line.
- [ ] Docs:
  - Replace the "v0 payloads" section with "v1 payloads", using the Task 4 layout and the codec decisions.
  - In spec §10.2, add a `CONF` row.
  - In spec §10.3, record the error settings and the ladder.
  - In §16, add the calls made here.
- [ ] Run the full suite serially. Expected: all pass. Bake `SampleTests/Landing.mp4` with the CLI and check that it prints frames and joints.
- [ ] Commit: `feat(codec): bake and open .chaos codec v1; v0 removed`.

### Task 7: ACL comparison bench and the phase gate (needs D1, D2)

**Files:**
- Create `tools/codec_bench/CMakeLists.txt`, `bvh.h/.cpp`, `main.cpp`, and `cmake/Acl.cmake`.
- Modify the top-level `CMakeLists.txt` (`option(CHAOS_CODEC_BENCH ... OFF)`).
- Test `tests/codec/test_bvh.cpp`, which is built only when the bench is on.

**Interfaces produced:**
- `Result<Clip> load_bvh(const std::filesystem::path&, float unit_to_m)`.
  - Reads `HIERARCHY` (ROOT/JOINT, OFFSET, CHANNELS in any order and count; End Site ignored) and `MOTION` (`Frames:`, `Frame Time:`).
  - Rotation channels compose in file order. Root position channels go to `Clip::root`.
- Bench CLI: `chaos_codec_bench [--unit-to-m 0.01] <file.bvh | project_dir>...`.
  - A project dir is opened with `Project::open` and baked with `bake_clip`.
  - It prints one row per clip: name, frames, bones, height_m, raw_bytes (F·(12 + 16·B)), chaos_bytes (TRAK + SEGM payloads), acl_bytes, chaos_max_err_cm, acl_max_err_cm.
  - It exits with 1 if any chaos max error is > 0.01 cm.
- ACL settings: `acl::get_default_compression_settings()`; every track gets `precision = 0.0001` and `shell_distance = 0.03` (metres). ACL's error is measured with our `bone_errors` on ACL's decompressed samples.

- [ ] Write the failing test "a two-joint BVH loads with offsets, channels and frames". It is an inline 2-joint BVH string with ZXY rotation order and 3 frames. Check the parents, the offsets × unit, root positions, and that frame 1's rotation equals Rz·Rx·Ry of the channel values within 1e-6.
- [ ] Run, expect FAIL; implement the loader; run, expect PASS.
- [ ] Add ACL through FetchContent (`GIT_TAG v2.1.0`, `GIT_SUBMODULES external/rtm`) and write the bench.
- [ ] Gate run: `cmake --preset release -DCHAOS_CODEC_BENCH=ON && cmake --build --preset release && ./build/release/tools/codec_bench/chaos_codec_bench SampleTests/CMU/*.bvh SampleTests/Test SampleTests/Test1 SampleTests/Test2`.
  - Expected: exit 0, with every chaos_max_err_cm ≤ 0.01. Each CMU height_m is between 1.4 and 2.0; if not, rerun with the right `--unit-to-m` and record it.
- [ ] Paste the table into `docs/PROJECT_STATUS.md` under "Evaluation results".
- [ ] Commit: `feat(codec): ACL comparison bench; phase 3 gate results`.

### Task 8: Reader fuzzing

**Files:** None new; this uses the fuzz preset.

- [ ] Run:
  - `cmake --preset fuzz && cmake --build --preset fuzz`
  - `./build/fuzz/fuzz/fuzz_container -max_total_time=900 fuzz/corpus`
  - Expected: no crash, no sanitizer report, and the run ends at the time limit.
- [ ] Add any new corpus files that libFuzzer kept and that are under 4 KB to `fuzz/corpus/`. Note the run (time, executions, corpus size) in PROJECT_STATUS.
- [ ] Commit: `test(codec): 15-minute reader fuzz run on codec v1`.
