# Chaos Engine Phase 0 (Foundations) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A C++ project that builds with one command, has a tested error type, atomic file I/O, the frozen `.chaos` container (writer + validating reader), an undoable command system with a replayable log, a fuzz harness, and a Vulkan + Dear ImGui window that opens on MoltenVK and KosmicKrisp.

**Architecture:** Static libraries `chaos_core`, `chaos_codec`, `chaos_command` with no UI knowledge; executable `chaos_app` owns the window. Dependencies are fetched and pinned with CMake `FetchContent`; Vulkan comes from the installed SDK in `/usr/local`. Every fallible call returns `chaos::Result<T>` (`std::expected<T, chaos::Error>`).

**Tech Stack:** C++23, CMake ≥ 3.28 + Ninja, Catch2 v3, xxHash, GLFW 3.4, vk-bootstrap, Dear ImGui (docking branch), Vulkan 1.3 core, libFuzzer (Homebrew LLVM).

**Spec:** `docs/superpowers/specs/2026-12-08-chaos-engine-design.md`

## Phase map (v1 = phases 0–6)

Each phase gets its own plan file when the previous one is done.

| Phase | Plan | Delivers |
|---|---|---|
| 0 Foundations | this file | Build, core, container, commands, fuzz, window |
| 1 Vertical slice | next | FFmpeg decode, RTMPose via ONNX Runtime, naive lift, codec v0 (raw floats in `SEGM`), project folder with cached detections, viewport skeleton playback |
| 2 3D and cleanup | later | Reject/fill, filters, Taylor lift + shortest-path signs, bone lengths, rotations, contacts, foot-lock IK |
| 3 Codec | later | Codec v1, ACL comparison, reader fuzzing on real chunks |
| 4 Rig and similarity | later | ufbx import, bone mapping, similarity solver, score timeline, auto-tune, `RIGS` |
| 5 Editor and key poses | later | Timeline, KLT correction, key poses, springs, props, events |
| 6 Director and hardening | later | Footprint scheduler, Director agent, driver bundling, LGPL compliance, perf, licence review |

## Global Constraints

- C++23 (`std::expected`); Apple clang 21 builds it; no compiler extensions.
- No exceptions cross a library boundary; fallible functions return `chaos::Result<T>`.
- Permissive licences only (MIT, BSD, Apache, zlib, MPL2). No GPL code.
- Nothing in this repo depends on Unity.
- Vulkan: 1.3 core features only (dynamic rendering, synchronization2); always enable `VK_KHR_portability_enumeration` + `VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR` when the instance offers it; no geometry shaders, point polygon mode or wide lines.
- `.chaos` is little-endian; every chunk payload starts on a 16-byte boundary.
- Same input → byte-identical writer output (same machine and build).
- Debug preset builds with ASan + UBSan.
- Every dependency fetched with an exact tag or commit, at least two weeks old.

**Deviations from the design, decided here (update the design doc in Task 3):**
- Critical vs ancillary is flag bit 0 of the chunk, not type-name case (our chunk names are all upper case).
- `vcpkg`, `volk` and VMA are not needed in phase 0. Package manager is chosen in phase 1 when FFmpeg and ONNX Runtime arrive; VMA arrives with the first GPU buffers.
- The footprint-based parallel scheduler moves to phase 6 (its only user is the Director).

## Review Focus

1. A truncated `.chaos` file (cut mid-chunk or mid-trailer) must be rejected with `Errc::truncated`, never read past the end. → Task 4.
2. A chunk whose declared length overflows the file (e.g. `0xFFFFFFFF`) must be rejected with `Errc::out_of_range` without integer overflow. → Task 4.
3. Two chunks of the same type must be rejected with `Errc::duplicate_chunk`, so a reader never has to guess which wins. → Task 4.
4. Saving into a missing directory, or failing mid-write, must leave the old file intact and no temp file behind. → Task 2.
5. A command whose params contain a newline must be refused, or the log becomes unreplayable. → Task 5.

---

## File structure

```
CMakeLists.txt               top level: options, FetchContent, subdirs
CMakePresets.json            debug (ASan/UBSan), release, fuzz
cmake/Deps.cmake             all FetchContent declarations, pinned
src/core/error.h             Errc, Error, Result<T>
src/core/log.h, log.cpp      log levels to stderr
src/core/file_io.h, .cpp     read_file, write_file_atomic
src/codec/fourcc.h           FourCC type + fourcc("SKEL")
src/codec/container.h        ChunkIn, Chunk, Container, write/parse API
src/codec/container_write.cpp
src/codec/container_read.cpp
src/command/command.h        Command, CommandRegistry
src/command/command_stack.h, .cpp
src/app/main.cpp             window + ImGui loop, --probe mode
src/app/vk_context.h, .cpp   instance, device, swapchain, frame loop
tests/…                      one test file per source unit
fuzz/fuzz_container.cpp
docs/format/chaos-container.md   byte-level spec, the Unity contract
```

---

### Task 1: Build skeleton, error type, logging

**Files:**
- Create: `CMakeLists.txt`, `CMakePresets.json`, `cmake/Deps.cmake`, `src/core/error.h`, `src/core/log.h`, `src/core/log.cpp`, `src/core/CMakeLists.txt`, `tests/CMakeLists.txt`, `tests/core/test_error.cpp`
- Modify: `.gitignore` (add `build/`)

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  enum class Errc { io, bad_signature, unsupported_version, truncated, bad_alignment,
                    hash_mismatch, unknown_critical_chunk, duplicate_chunk, out_of_range,
                    invalid_argument, command_failed, nothing_to_undo, nothing_to_redo,
                    unknown_command, vulkan };
  struct Error { Errc code; std::string message; };
  template <class T> using Result = std::expected<T, Error>;
  Error make_error(Errc code, std::string message);
  std::string_view to_string(Errc code);          // "truncated", "hash_mismatch", …
  enum class LogLevel { debug, info, warn, error };
  void log(LogLevel level, std::string_view message);   // "[warn] message\n" to stderr
  void set_log_level(LogLevel min);
  }
  ```
- Targets: `chaos_core` (static lib), `chaos_tests` (Catch2, registered with CTest via `catch_discover_tests`).
- Presets: `debug` (Ninja, `-fsanitize=address,undefined`), `release` (Ninja, `-O2`), `fuzz` (added in Task 6).

- [ ] **Step 1: Write the failing test** `tests/core/test_error.cpp`

```cpp
TEST_CASE("Result carries value or error") {
  chaos::Result<int> ok = 7;
  chaos::Result<int> bad = std::unexpected(chaos::make_error(chaos::Errc::truncated, "cut at 40"));
  REQUIRE(ok.value() == 7);
  REQUIRE_FALSE(bad.has_value());
  REQUIRE(bad.error().code == chaos::Errc::truncated);
  REQUIRE(chaos::to_string(chaos::Errc::truncated) == "truncated");
}
```

- [ ] **Step 2: Configure and run, expect failure**

Run: `cmake --preset debug && cmake --build --preset debug && ctest --preset debug`
Expected: build fails, `core/error.h` not found.

- [ ] **Step 3: Implement** `error.h`, `log.h/.cpp`, the three CMake files and presets. Pin Catch2 to a v3 release tag in `cmake/Deps.cmake`. Include path root is `src/` so headers are `#include "core/error.h"`.

- [ ] **Step 4: Run tests, expect pass**

Run: `cmake --build --preset debug && ctest --preset debug --output-on-failure`
Expected: `100% tests passed`.

- [ ] **Step 5: Commit**

```bash
git add CMakeLists.txt CMakePresets.json cmake src/core tests .gitignore
git commit -m "build: CMake skeleton, chaos::Result error type, logging"
```

---

### Task 2: Atomic file I/O

**Files:**
- Create: `src/core/file_io.h`, `src/core/file_io.cpp`, `tests/core/test_file_io.cpp`

**Interfaces:**
- Consumes: `chaos::Result`, `chaos::Errc::io`
- Produces:
  ```cpp
  namespace chaos {
  Result<std::vector<std::byte>> read_file(const std::filesystem::path& path);
  Result<void> write_file_atomic(const std::filesystem::path& path, std::span<const std::byte> data);
  }
  ```
  `write_file_atomic` writes `<path>.tmp-<pid>` in the same directory, flushes and `fsync`s it, then `std::filesystem::rename`s over `path`. On any failure it removes the temp file and returns `Errc::io` with the OS message.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("write then read round-trips bytes")        // write {1,2,3}, read back, equal
TEST_CASE("write replaces an existing file")          // write A, write B, read == B
TEST_CASE("write into missing directory fails cleanly") {
  auto r = chaos::write_file_atomic(tmp / "no_such_dir" / "x.chaos", bytes);
  REQUIRE(r.error().code == chaos::Errc::io);
  REQUIRE_FALSE(std::filesystem::exists(tmp / "no_such_dir"));
}
TEST_CASE("failed write leaves old file and no temp") {
  // write "old"; make directory read-only (chmod 0500); write "new" → Errc::io;
  // restore perms; read == "old"; no entry in dir matching "*.tmp-*"
}
TEST_CASE("read of missing file is Errc::io")
```
Use a per-test directory under `std::filesystem::temp_directory_path()`.

- [ ] **Step 2: Run, expect failure** — `ctest --preset debug -R file` → link error, `write_file_atomic` undefined.
- [ ] **Step 3: Implement** with `<fstream>` for writing plus POSIX `open`/`fsync`/`close` on the temp file (guarded by `#ifdef _WIN32` → `_commit` later; `shortcut: POSIX only, add Windows branch when porting`).
- [ ] **Step 4: Run, expect pass** — `ctest --preset debug -R file --output-on-failure` → all pass.
- [ ] **Step 5: Commit** — `git commit -m "core: atomic file write and read"`

---

### Task 3: `.chaos` container writer and the format spec

**Files:**
- Create: `src/codec/fourcc.h`, `src/codec/container.h`, `src/codec/container_write.cpp`, `src/codec/CMakeLists.txt`, `tests/codec/test_container_write.cpp`, `tests/codec/golden/two_chunks.chaos`, `docs/format/chaos-container.md`
- Modify: `cmake/Deps.cmake` (xxHash, pinned v0.8.x), `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` §10.1 (critical = flag bit 0)

**Byte layout (frozen, version 1.0):**

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | signature `89 43 48 41 4F 53 0D 0A` |
| 8 | 2 | u16 major = 1 |
| 10 | 2 | u16 minor = 0 |
| 12 | 4 | u32 file flags = 0 |
| 16 | … | chunks, back to back |

Each chunk:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | u32 payload length (unpadded) |
| 4 | 4 | type, 4 ASCII chars |
| 8 | 4 | u32 flags; bit 0 = critical |
| 12 | 4 | u32 reserved = 0 |
| 16 | len | payload |
| 16+len | pad | zeros up to a multiple of 16 |
| … | 8 | u64 XXH64 (seed 0) of the 16-byte chunk header + unpadded payload |
| … | 8 | u64 reserved = 0 |

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  using FourCC = std::array<char, 4>;
  consteval FourCC fourcc(const char (&s)[5]);
  inline constexpr std::uint32_t kChunkCritical = 1u << 0;
  inline constexpr std::uint16_t kContainerMajor = 1, kContainerMinor = 0;
  struct ChunkIn { FourCC type; std::uint32_t flags; std::span<const std::byte> payload; };
  std::vector<std::byte> write_container(std::span<const ChunkIn> chunks);
  }
  ```

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("empty container is just the 16-byte header")   // size 16, bytes match table
TEST_CASE("chunk header, padding and trailer are aligned") {
  // one chunk "SKEL", critical, payload of 5 bytes
  // total size = 16 + 16 + 16 (5 padded) + 16 = 64
  // bytes 32..36 = payload, 37..47 = 0, 48..55 = XXH64 of bytes[16..37), 56..63 = 0
}
TEST_CASE("zero-length payload still gets header and trailer")  // size 16 + 32
TEST_CASE("output is byte-identical to golden file")
  // chunks SKEL(critical, "abc") + META(ancillary, 20 bytes 0..19) == golden/two_chunks.chaos
TEST_CASE("same input twice gives identical bytes")
```

- [ ] **Step 2: Run, expect failure** (`write_container` undefined).
- [ ] **Step 3: Implement** `write_container`. Generate `golden/two_chunks.chaos` once from the implementation, inspect it with `xxd` against the table above, then commit it.
- [ ] **Step 4: Write** `docs/format/chaos-container.md`: the two tables above, the reader rules from Task 4, and the planned chunk list (SKEL, TRAK, SEGM, CNTC, EVNT, META, RIGS) marked "payload defined in later versions". This file is the contract the Unity plugin implements.
- [ ] **Step 5: Run, expect pass**; update design doc §10.1 line about type-name case to "flag bit 0 = critical".
- [ ] **Step 6: Commit** — `git commit -m "codec: frozen .chaos container writer and format spec"`

---

### Task 4: Validating container reader

**Files:**
- Create: `src/codec/container_read.cpp`, `tests/codec/test_container_read.cpp`
- Modify: `src/codec/container.h`

**Interfaces:**
- Consumes: Task 3 layout, `write_container` (tests build inputs with it)
- Produces:
  ```cpp
  namespace chaos {
  struct Chunk { FourCC type; std::uint32_t flags; std::span<const std::byte> payload; };
  struct Container {
    std::uint16_t major, minor; std::uint32_t flags;
    std::vector<Chunk> chunks;                       // known types only, file order
    const Chunk* find(FourCC type) const;            // nullptr if absent
  };
  Result<Container> parse_container(std::span<const std::byte> file,
                                    std::span<const FourCC> known_types);
  }
  ```
  Spans point into `file`; caller keeps `file` alive.

Rules, checked in this order: size ≥ 16 else `truncated`; signature else `bad_signature`; `major != 1` → `unsupported_version` (higher minor is accepted); per chunk: 16-byte header present else `truncated`; `16 + padded(len) + 16` fits in remaining bytes, computed in `uint64_t`, else `out_of_range`; hash else `hash_mismatch`; type seen before → `duplicate_chunk`; unknown type with critical bit → `unknown_critical_chunk`; unknown ancillary → skipped; leftover bytes after the last chunk that cannot hold a chunk header → `truncated`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("round-trip: parse(write(x)) returns same chunks")
TEST_CASE("higher minor version is accepted")           // patch byte 10 to 1
TEST_CASE("major 2 is unsupported_version")
TEST_CASE("bad signature")                               // flip byte 0
TEST_CASE("truncated mid-payload and mid-trailer")       // drop last 1 byte, last 20 bytes → truncated or out_of_range, never crash
TEST_CASE("length 0xFFFFFFFF is out_of_range")
TEST_CASE("one flipped payload byte is hash_mismatch")
TEST_CASE("two SKEL chunks are duplicate_chunk")
TEST_CASE("unknown critical chunk fails, unknown ancillary is skipped")
TEST_CASE("misaligned trailing bytes are truncated")     // append 7 zero bytes
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement** `parse_container`; read integers with `std::memcpy` into fixed-width types (no casts of misaligned pointers).
- [ ] **Step 4: Run under the debug preset (ASan/UBSan), expect pass and no sanitizer report.**
- [ ] **Step 5: Commit** — `git commit -m "codec: validating .chaos container reader"`

---

### Task 5: Command system with undo, transactions and replayable log

**Files:**
- Create: `src/command/command.h`, `src/command/command_stack.h`, `src/command/command_stack.cpp`, `src/command/CMakeLists.txt`, `tests/command/test_command_stack.cpp`

**Interfaces:**
- Consumes: `chaos::Result`, `Errc::{command_failed, nothing_to_undo, nothing_to_redo, unknown_command, invalid_argument}`
- Produces:
  ```cpp
  namespace chaos {
  class Command {
  public:
    virtual ~Command() = default;
    virtual std::string_view name() const = 0;
    virtual std::string params() const = 0;   // one line, no '\n'
    virtual Result<void> apply() = 0;
    virtual void revert() = 0;                // only called after a successful apply
  };
  using CommandFactory = std::function<Result<std::unique_ptr<Command>>(std::string_view params)>;
  class CommandRegistry {
  public:
    void add(std::string name, CommandFactory factory);
    Result<std::unique_ptr<Command>> make(std::string_view name, std::string_view params) const;
  };
  class CommandStack {
  public:
    Result<void> execute(std::unique_ptr<Command> cmd);
    Result<void> transaction(std::vector<std::unique_ptr<Command>> cmds);  // all or nothing, one undo step
    Result<void> undo();
    Result<void> redo();
    const std::vector<std::string>& log() const;
    static Result<void> replay(std::span<const std::string> log, const CommandRegistry& reg, CommandStack& into);
  };
  }
  ```
  Log lines: `exec\t<name>\t<params>`, `begin`, `end`, `undo`, `redo`. A new `execute` or `transaction` clears the redo stack. A failed command is not logged.

Tests use a test-only `AddCommand` that adds `n` to an `int&` and a `FailCommand` whose `apply` returns `command_failed`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_CASE("execute, undo, redo")                     // 0 → +5 → 5; undo → 0; redo → 5
TEST_CASE("undo on empty stack is nothing_to_undo")  // state unchanged
TEST_CASE("redo cleared by new execute")
TEST_CASE("transaction rolls back when 3rd command fails") {
  // +1, +2, Fail → result command_failed; value back to 0; log has no begin/end; undo → nothing_to_undo
}
TEST_CASE("successful transaction is one undo step") // +1,+2,+3 → 6; undo → 0
TEST_CASE("params containing newline are invalid_argument")
TEST_CASE("replay of log reproduces final state") {
  // run: +5, txn(+1,+2), undo, +10, undo, redo → value 15
  // fresh int + registry, replay(stack.log()) → 15 and identical log
}
TEST_CASE("replay with unknown command name is unknown_command")
```

- [ ] **Step 2: Run, expect failure.**
- [ ] **Step 3: Implement.** Undo stack holds groups (`std::vector<std::unique_ptr<Command>>`); undo reverts a group in reverse order.
- [ ] **Step 4: Run, expect pass.**
- [ ] **Step 5: Commit** — `git commit -m "command: undoable command stack, transactions, replayable log"`

---

### Task 6: Fuzz harness for the container reader

**Files:**
- Create: `fuzz/fuzz_container.cpp`, `fuzz/CMakeLists.txt`, `fuzz/corpus/` (seeded with `tests/codec/golden/two_chunks.chaos`)
- Modify: `CMakePresets.json` (preset `fuzz`), top-level `CMakeLists.txt` (option `CHAOS_FUZZ`, default OFF)

**Interfaces:**
- Consumes: `parse_container` with known types `SKEL, TRAK, SEGM, CNTC, EVNT, META, RIGS`

The `fuzz` preset sets `CMAKE_CXX_COMPILER=/opt/homebrew/opt/llvm/bin/clang++` and `-fsanitize=fuzzer,address,undefined`. Apple clang has no libFuzzer; install with `brew install llvm` if missing.

- [ ] **Step 1: Write** `LLVMFuzzerTestOneInput` calling `parse_container`; when it succeeds, assert every chunk payload span lies inside the input buffer.
- [ ] **Step 2: Build and run 60 s**

Run: `cmake --preset fuzz && cmake --build --preset fuzz && ./build/fuzz/fuzz/fuzz_container fuzz/corpus -max_total_time=60`
Expected: ends with `Done … runs` and no crash or sanitizer report.
- [ ] **Step 3: Commit** — `git commit -m "fuzz: libFuzzer harness for .chaos container reader"`

---

### Task 7: Vulkan + Dear ImGui window with probe mode

**Files:**
- Create: `src/app/main.cpp`, `src/app/vk_context.h`, `src/app/vk_context.cpp`, `src/app/CMakeLists.txt`
- Modify: `cmake/Deps.cmake` (GLFW 3.4, vk-bootstrap, Dear ImGui docking branch ≥ 1.92.8), `tests/CMakeLists.txt` (CTest entry for the probe)

**Interfaces:**
- Consumes: `chaos::Result`, `Errc::vulkan`, `chaos::log`
- Produces:
  ```cpp
  namespace chaos {
  struct GpuInfo { std::string device_name; std::string driver_name; std::uint32_t api_version; };
  class VkContext {
  public:
    static Result<VkContext> create(GLFWwindow* window);   // nullptr = headless (no surface/swapchain)
    GpuInfo info() const;
    Result<void> draw_frame();   // acquire, ImGui render via dynamic rendering, present; recreates swapchain on resize
    ~VkContext();                // waits idle, destroys in reverse order
  };
  }
  ```
  `chaos_app --probe`: headless `VkContext`, prints `device: <name>` and `driver: <name>`, exits 0; on failure prints the error and exits 1. Without `--probe`: a 1280×800 window titled "Chaos Engine" with a docking space and one panel showing `GpuInfo`.

- [ ] **Step 1: Add CTest** `probe` running `chaos_app --probe` expecting exit 0 and output matching `device: .+`.
- [ ] **Step 2: Run, expect failure** (target missing).
- [ ] **Step 3: Implement.** vk-bootstrap builds instance (API 1.3, portability enumeration when offered, validation layers in debug), device (requires `dynamicRendering`, `synchronization2`, `VK_KHR_portability_subset` when present) and swapchain. ImGui uses its GLFW + Vulkan backends with dynamic rendering. Out-of-date or suboptimal swapchain → recreate; minimized window (0×0) → skip frame.
- [ ] **Step 4: Verify on both drivers**

Run: `VK_DRIVER_FILES=/usr/local/share/vulkan/icd.d/MoltenVK_icd.json ./build/debug/src/app/chaos_app --probe`
Expected: `driver:` line names MoltenVK, exit 0.
Run: `VK_DRIVER_FILES=/usr/local/share/vulkan/icd.d/libkosmickrisp_icd.json ./build/debug/src/app/chaos_app --probe`
Expected: `driver:` line names KosmicKrisp, exit 0.
Run: `ctest --preset debug --output-on-failure` → all pass.
- [ ] **Step 5: Manual check:** launch `chaos_app`, resize, minimize, restore, close. Expected: no validation errors in the log, clean exit.
- [ ] **Step 6: Commit** — `git commit -m "app: Vulkan 1.3 + Dear ImGui window with --probe"`

---

## Phase 0 done when

- `cmake --preset debug && cmake --build --preset debug && ctest --preset debug` passes from a clean clone.
- Fuzzer runs 60 s clean.
- `chaos_app --probe` passes on MoltenVK and KosmicKrisp; window opens, resizes and closes without validation errors.
- `docs/format/chaos-container.md` matches the bytes the writer produces.
