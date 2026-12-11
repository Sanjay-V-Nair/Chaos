# Chaos Engine Phase 2 (3D and cleanup) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Turn cached 2D detections into a cleaned, filtered, 3D-lifted, rotation-based body animation with planted feet, stored in `.chaos` v0 and played in the viewer.

**Architecture:** A new deterministic chain in `solve` runs in spec §8.3 order: reject/fill/resample 2D → zero-lag Butterworth → Taylor lift with a beam/Viterbi sign search → median bone lengths → swing-twist rotations with limits → contacts → root pinning and two-bone foot IK. `bake_clip` calls one orchestrator (`solve_clip`) instead of `naive_lift`. The `.chaos` v0 payload changes from joint positions to a canonical 22-bone skeleton with local rotations, root translation and contact bits; the viewer plays it through forward kinematics. A synthetic-motion test helper (known 3D motion projected to 2D) is the ground truth for lift and rotation tests; an `--eval` CLI measures foot skate and angle stability on the owner's clips.

**Tech Stack:** C++23, CMake presets, Catch2 v3.8.1, existing `core`/`codec`/`command`/`pose2d`/`project`/`app` modules. No new dependencies.

**Spec:** `docs/superpowers/specs/2026-12-08-chaos-engine-design.md` (§7.3, §8.3, §9.3 depth-sign choice, §10, §12, §15 phase 2)

## Global Constraints

- "Every stage after 2D joint detection is a deterministic algorithm: the same input and settings produce byte-identical output on the same machine and build."
- "All module boundaries return `std::expected<T, chaos::Error>`. No exceptions cross a module boundary."
- "Conventions: right-handed, Y up, Z forward, metres, seconds."
- "Tracks: every bone stores a local rotation. Hips also store translation (root motion). No bone stores scale. Other bone translations are the bind pose and live in `SKEL`."
- "Scale: … from a subject height the user enters (default 1.75 m), with bone proportions from a standard anthropometric table. Video bone lengths are then the clip median rescaled to that height."
- "AI inside the data path" is an anti-goal: no learned model after 2D detection.
- "Memory-efficient: stream frames through bounded buffers." The solve chain works on the detection cache (a few KB per frame), never on decoded video.
- Owner rules (memory): no `git add`/`commit`/`push` unless the owner asks — the Commit steps below run only on request; single-purpose functions; MVC split in the app, `main.cpp` stays thin.
- Phase 1 behaviour kept: weak heels fall back to ankles/knees and a lowered face to nose/neck (spec §11.3 first bullet).

## Review Focus

1. Subject turns sideways or fully away (no face visible): torso facing must stay continuous, no 180° flip. → Task 5 test "a 180° turn keeps the torso facing continuous".
2. Variable frame rate or decoder gaps (missing timestamps): resampling to a uniform rate must interpolate across gaps, not shift time. → Task 3 test "uneven times resample onto a uniform grid".
3. Very short input (the 1-frame demo image, 2–5 frame clips): filter, lift, contacts and bake must succeed, not divide by zero. → Task 4 test "filtering 1, 2 and 5 samples returns them unchanged in length"; `bake_demo` keeps passing (Task 9).
4. A limb hidden for a long stretch (arm behind the body for 2 s): the fill must stay bounded and near the body, not fly off. → Task 3 test "a joint hidden for 60 frames is filled rigidly from its neighbours".
5. Noisy foot height hovering at the threshold, and a jump with both feet in the air: no contact flicker shorter than the minimum duration, no contact while airborne. → Task 7 tests "hysteresis and minimum duration stop flicker", "both feet airborne gives no contact".

---

## File structure

| File | Responsibility |
|---|---|
| `src/core/math.h`, `src/core/math.cpp` | `Vec3` operators, `Quat`, swing-twist (moves Vec3 helpers out of `orbit_camera.cpp`) |
| `src/solve/skeleton.h/.cpp` | Canonical 22-bone body skeleton, anthropometric bind pose, Halpe→canonical joint map |
| `src/solve/kinematics.h/.cpp` | Forward kinematics, two-bone IK |
| `src/solve/clean2d.h/.cpp` | Scale estimate (Phase 1 landmark tiers), reject, fill, uniform resample |
| `src/solve/filter.h/.cpp` | Zero-lag 2nd-order Butterworth, per-region cutoffs |
| `src/solve/taylor_lift.h/.cpp` | Per-bone depth magnitude, beam + Viterbi sign search |
| `src/solve/rotations.h/.cpp` | Median bone lengths, swing-twist local rotations with limits and twist carry |
| `src/solve/contacts.h/.cpp` | Contact detection with hysteresis/min duration, user overrides |
| `src/solve/foot_lock.h/.cpp` | Root pinning, foot IK with edge blending |
| `src/solve/solve_clip.h/.cpp` | Orchestrates the chain → `SolvedClip`; quality metrics |
| `src/solve/naive_lift.*` | Deleted in Task 9 (landmark tiers move to `clean2d`) |
| `src/codec/clip_v0.h/.cpp` | v0 payload revised: skeleton + rotations + root + contacts |
| `src/project/session.h/.cpp`, `analyze.cpp` | `set_contact` command; `bake_clip` uses `solve_clip` |
| `src/app/ui/*`, `src/app/eval_cli.*` | FK viewport, Contacts panel, `--eval` |
| `tests/solve/synthetic_motion.h/.cpp` | Known 3D motions → Halpe 2D tracks (test-only) |

---

### Task 1: Quaternion math and swing-twist

**Files:**
- Modify: `src/core/math.h`; Create: `src/core/math.cpp` (add to `chaos_core`); Modify: `src/app/orbit_camera.cpp` (use the shared Vec3 helpers, delete its local copies)
- Test: `tests/core/test_math.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  Vec3 operator+(Vec3, Vec3); Vec3 operator-(Vec3, Vec3); Vec3 operator*(Vec3, float);
  float dot(Vec3, Vec3); Vec3 cross(Vec3, Vec3); float length(Vec3); Vec3 normalize(Vec3);  // normalize(0) = 0
  struct Quat { float w = 1, x = 0, y = 0, z = 0; };
  Quat operator*(Quat, Quat); Quat conjugate(Quat); Quat normalize(Quat);
  Vec3 rotate(Quat, Vec3);
  Quat axis_angle(Vec3 axis, float radians);
  Quat from_to(Vec3 from, Vec3 to);           // shortest arc; opposite vectors rotate π about any perpendicular axis
  float angle_between(Quat, Quat);            // geodesic, radians, in [0, π]; q and -q are equal
  struct SwingTwist { Quat swing, twist; };   // q = swing * twist
  SwingTwist swing_twist(Quat q, Vec3 twist_axis);
  Quat look_rotation(Vec3 aim, Vec3 side, Vec3 bind_aim, Vec3 bind_side);  // maps bind frame onto (aim, side), Gram-Schmidt on side
  }
  ```

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("rotate by axis_angle quarter turn about Y sends Z to X")          // rotate(axis_angle({0,1,0}, π/2), {0,0,1}) ≈ {1,0,0}
TEST_CASE("from_to maps a onto b, including opposite vectors")             // random pairs and ({0,1,0},{0,-1,0})
TEST_CASE("swing_twist recombines and twist is about the axis")            // swing*twist ≈ q; rotate(twist, axis) ≈ axis; swing leaves no component about axis
TEST_CASE("angle_between treats q and -q as equal")                         // 0 for (q, -q); π/2 for quarter turn
TEST_CASE("look_rotation maps bind aim and side onto targets")
```
- [ ] **Step 2: Run** `ctest --preset debug -R "rotate by|from_to|swing_twist|angle_between|look_rotation"` — Expected: build fails, symbols missing.
- [ ] **Step 3: Implement** in `src/core/math.cpp`. Floats in storage, doubles inside `from_to`/`swing_twist` for stability.
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass (orbit camera tests unchanged).
- [ ] **Step 5: Commit** (only on request) — `core: quaternion math and swing-twist`

---

### Task 2: Canonical body skeleton and kinematics

**Files:**
- Create: `src/solve/skeleton.h/.cpp`, `src/solve/kinematics.h/.cpp` (add to `chaos_solve`)
- Test: `tests/solve/test_skeleton.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  inline constexpr int kBoneCount = 22;
  enum Bone : int { Hips, Spine, Chest, UpperChest, Neck, Head,
                    LeftShoulder, LeftUpperArm, LeftLowerArm, LeftHand,
                    RightShoulder, RightUpperArm, RightLowerArm, RightHand,
                    LeftUpperLeg, LeftLowerLeg, LeftFoot, LeftToes,
                    RightUpperLeg, RightLowerLeg, RightFoot, RightToes };
  extern const std::array<std::string_view, kBoneCount> kBoneNames;   // Unity Humanoid names as in the enum
  extern const std::array<std::int16_t, kBoneCount> kBoneParents;     // Hips = -1
  struct Skeleton { std::array<Vec3, kBoneCount> offsets; };          // bind translation in parent space, metres
  Skeleton anthropometric_skeleton(float height_m);                  // T-pose, see table
  // World joint positions: root translation + local rotations, parents before children.
  std::array<Vec3, kBoneCount> forward_kinematics(const Skeleton&, Vec3 root, std::span<const Quat, kBoneCount> local);
  std::array<Quat, kBoneCount> world_rotations(std::span<const Quat, kBoneCount> local);
  // Two-bone IK: rotates a (hip) and b (knee) in world space so c (ankle) reaches target; bend plane holds pole.
  struct TwoBoneResult { Quat a_world, b_world; };
  TwoBoneResult two_bone_ik(Vec3 a, Vec3 b, Vec3 c, Quat a_world, Quat b_world, Vec3 target, Vec3 pole);
  // Halpe joint (2D) that marks each bone's head, or -1 for bones placed by interpolation (Spine, Chest, UpperChest).
  extern const std::array<std::int16_t, kBoneCount> kBoneFromHalpe;
  }
  ```
- Bind pose (H = height; Winter's segment table). T-pose facing +Z, left = +X. Offsets are the child's translation in the parent's space with identity bind rotations:

  | Bone | Offset from parent |
  |---|---|
  | Hips | (0, 0.530H, 0) — root bind position |
  | Spine, Chest, UpperChest, Neck | (0, k·0.288H, 0) with k = 0.25, 0.30, 0.25, 0.20 |
  | Head | (0, 0.052H, 0) (top of head is a further 0.130H, used only for drawing and scale) |
  | Left/RightShoulder | (±0.020H, 0, 0) from UpperChest |
  | Left/RightUpperArm | (±0.109H, 0, 0) |
  | Left/RightLowerArm | (±0.186H, 0, 0) |
  | Left/RightHand | (±0.146H, 0, 0) (hand length 0.108H, drawing only) |
  | Left/RightUpperLeg | (±0.0955H, 0, 0) from Hips |
  | Left/RightLowerLeg | (0, −0.245H, 0) |
  | Left/RightFoot | (0, −0.246H, 0) — ankle, 0.039H above the floor |
  | Left/RightToes | (0, −0.039H, 0.130H) — ball of the foot on the floor |

  `kBoneFromHalpe`: Hips 19, Neck 18, Head 17, Shoulders 18 (bone starts at the neck), UpperArm 5/6, LowerArm 7/8, Hand 9/10, UpperLeg 11/12, LowerLeg 13/14, Foot 15/16, Toes 20/21 (left/right).

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("canonical skeleton has 22 bones in parent-first order")         // parents[i] < i for i > 0
TEST_CASE("bind pose stands height tall with feet on the floor")           // FK identity: toes y ≈ 0; head y + 0.130H ≈ H (1e-4)
TEST_CASE("forward kinematics applies a knee bend")                        // 90° about X on LeftLowerLeg moves LeftFoot to z = ±0.246H at knee height
TEST_CASE("two_bone_ik reaches a reachable target and keeps the knee on the pole side")
TEST_CASE("two_bone_ik straightens toward an unreachable target without NaN")
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement.** Two-bone IK: law of cosines for the knee angle, clamp the reach to (|ab|+|bc|)·0.9999, bend axis = normalize(cross(target−a, pole−a)).
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass.
- [ ] **Step 5: Commit** (only on request) — `solve: canonical body skeleton, FK and two-bone IK`

---

### Task 3: 2D cleanup — scale, reject, fill, resample

**Files:**
- Create: `src/solve/clean2d.h/.cpp`
- Test: `tests/solve/test_clean2d.cpp`

**Interfaces:**
- Consumes: `Pose2D`, `kHalpeParents` (pose2d), Task 2 bind lengths.
- Produces:
  ```cpp
  namespace chaos {
  struct Track2D {                                   // uniform time grid
    double rate_hz = 30;                             // samples per second
    double start_s = 0;
    std::vector<std::array<Keypoint, kHalpeCount>> frames;   // score 0 = missing after fill failed
    std::vector<std::array<bool, kHalpeCount>> filled;       // true where the value was filled, not observed
  };
  struct ScaleEstimate { float px_per_m; float ground_y_px; float origin_x_px; };
  // Phase 1 landmark tiers (head→nose→neck, heel→ankle→knee), median over frames. no_subject if none.
  Result<ScaleEstimate> estimate_scale(std::span<const std::optional<Pose2D>> track, float height_m, float min_score);
  // Marks a joint missing when score < min_score, or when its bone's 2D length exceeds 1.15 · L · px_per_m.
  std::vector<std::optional<Pose2D>> reject_joints(std::span<const std::optional<Pose2D>> track, const ScaleEstimate&,
                                                   float height_m, float min_score);
  // Gaps ≤ 8 samples: cubic Hermite (Catmull-Rom tangents) per coordinate. Longer gaps: rigid 2D similarity fit
  // from the 3 nearest joints (tree distance) that are visible both in the gap frame and in the nearest frame where
  // all four are visible. No such frame: carry the last observed value. Then linear resample onto
  // rate_hz = clamp(round(1 / median dt), 24, 60).
  Result<Track2D> fill_and_resample(std::span<const double> times, std::span<const std::optional<Pose2D>> track);
  }
  ```

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("scale comes from heels, else ankles, else knees")                 // ported from Phase 1 naive_lift tests
TEST_CASE("low score and over-long bones are rejected")                     // forearm 2D length 1.3·L·s → wrist score 0
TEST_CASE("a short gap is filled by a smooth curve through its neighbours")  // linear motion, 5-frame gap → exact line (1e-4 px)
TEST_CASE("a joint hidden for 60 frames is filled rigidly from its neighbours") // body translates; filled wrist keeps its offset to elbow/shoulder/neck within 1 px
TEST_CASE("uneven times resample onto a uniform grid")                     // times {0,.033,.1,.133} (one dropped frame) → 30 Hz, 5 samples, x linear in t
TEST_CASE("a single frame stays a single sample")
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement.** Missing whole frames (`nullopt`) count as gaps for every joint.
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass.
- [ ] **Step 5: Commit** (only on request) — `solve: 2D reject, fill and uniform resample`

---

### Task 4: Zero-lag Butterworth filter

**Files:**
- Create: `src/solve/filter.h/.cpp`
- Test: `tests/solve/test_filter.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  // 2nd-order low-pass run forward then backward (filtfilt). Design cutoff = cutoff_hz / 0.802 so the
  // two-pass response has its -3 dB point at cutoff_hz. Edges: odd reflection, pad = min(n-1, 3·order·2).
  // n < 3 returns the input unchanged. cutoff ≥ 0.45·rate returns the input unchanged.
  std::vector<double> butterworth_zero_lag(std::span<const double> x, double rate_hz, double cutoff_hz);
  // Per-region cutoffs: torso/head 6 Hz, arms/legs 6 Hz, wrists/ankles/toes/heels 9 Hz. Filters x and y of
  // observed and filled samples; scores unchanged.
  Track2D filter_track(const Track2D&);
  inline constexpr double kBodyCutoffHz = 6.0, kEndCutoffHz = 9.0;
  }
  ```

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("a constant signal passes unchanged")                     // 1e-9
TEST_CASE("a 1 Hz sine at 30 Hz keeps amplitude and phase")        // gain within 1 %, zero lag: peak index unchanged
TEST_CASE("a 12 Hz sine is attenuated below 10 %")
TEST_CASE("filtering 1, 2 and 5 samples returns them unchanged in length") // no NaN
TEST_CASE("output is bit-identical across runs")
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement** (bilinear-transform biquad, doubles).
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass.
- [ ] **Step 5: Commit** (only on request) — `solve: zero-lag Butterworth filter`

---

### Task 5: Taylor lift with shortest-path depth signs

**Files:**
- Create: `src/solve/taylor_lift.h/.cpp`, `tests/solve/synthetic_motion.h/.cpp` (test-only), `tests/solve/test_taylor_lift.cpp`

**Interfaces:**
- Consumes: Tasks 1–4.
- Produces:
  ```cpp
  namespace chaos {
  struct Lifted3D {
    double rate_hz, start_s;
    std::vector<std::array<Vec3, kBoneCount>> joints;   // world, metres; bone heads in canonical order
    std::vector<std::array<float, kBoneCount>> confidence;
    // All Halpe points in metres; points that are not bone heads (eyes, ears, head top, small toes, heels)
    // take the depth of the bone head they hang from (Head or Foot). Used for Head/Foot side vectors and drawing.
    std::vector<std::array<Vec3, kHalpeCount>> halpe;
  };
  inline constexpr int kSignBeam = 16;
  // Per frame: canonical 2D joints from Halpe (Spine/Chest/UpperChest at 0.25/0.55/0.80 along hips→neck),
  // metres = (u - origin_x)/s, (ground_y - v)/s. Per bone: ΔZ = ±sqrt(max(0, L² - Δ2D²)), L from
  // anthropometric_skeleton(height). Root Z = 0. Sign search: see algorithm below.
  Result<Lifted3D> taylor_lift(const Track2D&, const ScaleEstimate&, float height_m);
  }
  // tests/solve/synthetic_motion.h (namespace chaos::test)
  enum class Motion { stand, squat, arm_raise, turn_180, walk_in_place, jump };
  struct Synthetic { std::vector<double> times; std::vector<std::optional<Pose2D>> track;
                     std::vector<std::array<Quat, kBoneCount>> local; std::vector<Vec3> root; Skeleton skel; };
  // FK of the canonical skeleton at 30 Hz, orthographic projection, 300 px per metre, ground at y = 900 px,
  // Halpe face/feet points derived from Head/Foot frames, Gaussian noise sigma_px with a fixed seed.
  Synthetic make_motion(Motion, double seconds, float height_m, float sigma_px, std::uint32_t seed);
  ```
- Sign search (spec §9.3; fixed order, fixed tie-break by lower candidate index):
  1. Bones with |ΔZ| < 0.02·L have no sign choice (ΔZ = 0).
  2. Frame 0 candidates: all bones +, then each single ambiguous bone flipped, then greedy improvement by node cost; keep the best `kSignBeam`.
  3. Frame f candidates: each kept candidate of f−1 plus its single-bone flips, scored by node cost, best `kSignBeam` kept.
  4. Node cost = joint-limit violation: knee bends forward (shin ahead of thigh along body forward by > 0.1·L), toes behind the ankle along forward, nose behind the neck along forward when the nose score ≥ 0.3. Body forward = normalize(cross(right hip − left hip, up))-signed so that +Z faces the camera at frame 0 when the nose is visible.
  5. Edge cost = Σ joints |p_f − p_{f−1}|² (velocity). Viterbi over the kept candidates picks the path with least total cost.
- Ruling to record: spec says "joint-velocity change"; first-order velocity is used because second-order needs pair states and the beam already removes most flips — revisit if the turn test fails.

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("lifted bone lengths equal the anthropometric lengths")          // stand, no noise: |len - L| < 1e-4 for foreshortened bones
TEST_CASE("squat recovers knee depth signs every frame")                   // knee z sign matches ground truth in 100 % of frames
TEST_CASE("arm raise toward the camera recovers the sign")
TEST_CASE("a 180° turn keeps the torso facing continuous")                 // no frame where forward·forward_prev < 0
TEST_CASE("noise 3 px keeps joint error under 4 cm")                       // walk_in_place, mean per-joint error
TEST_CASE("lift is bit-identical across runs")
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement** `taylor_lift` and the test helper.
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass.
- [ ] **Step 5: Commit** (only on request) — `solve: Taylor lift with beam/Viterbi depth signs`

---

### Task 6: Bone lengths and rotations

**Files:**
- Create: `src/solve/rotations.h/.cpp`
- Test: `tests/solve/test_rotations.cpp`

**Interfaces:**
- Consumes: `Lifted3D`, `Skeleton`, Task 1 math.
- Produces:
  ```cpp
  namespace chaos {
  struct BodyAnim {
    double rate_hz, start_s;
    Skeleton skel;                                        // median lengths, rescaled to height
    std::vector<Vec3> root;                               // Hips world translation per frame
    std::vector<std::array<Quat, kBoneCount>> local;      // Hips local = world rotation
    std::vector<std::array<float, kBoneCount>> confidence;
  };
  struct JointLimit { float swing_deg, twist_deg; };
  extern const std::array<JointLimit, kBoneCount> kJointLimits;
  // Bone lengths: median per bone of |child − head| over frames with confidence ≥ 0.3, then all scaled so the
  // bind standing height equals height_m. Rotations: world = look_rotation(aim, side, bind_aim, bind_side) per
  // bone, local = parent_world⁻¹ · world, then swing-twist about the bind aim, clamped to kJointLimits.
  // When a limb is straight (angle between upper and lower < 10°), side is undefined: keep the previous frame's twist.
  Result<BodyAnim> solve_rotations(const Lifted3D&, float height_m);
  }
  ```
- Aim / side per bone: Hips aim Spine, side right−left UpperLeg; Spine/Chest aim next spine joint, side lerp hip line→shoulder line (0, 0.5); UpperChest and Neck side = shoulder line; Head aim = head top (from Halpe 17), side = right ear − left ear if both seen, else carry; Shoulders aim UpperArm, side = parent side; UpperArm/LowerArm aim next joint, side = normal of the arm plane (shoulder, elbow, wrist); Hand local = identity; UpperLeg/LowerLeg aim next joint, side = normal of the leg plane; Foot aim = big toe, side = big toe − small toe; Toes local = identity.
- `kJointLimits` (swing°, twist°): spine bones 35/20, Neck 45/45, Head 45/60, Shoulder 25/0, UpperArm 170/90, LowerArm 150/10, Hand 0/0, UpperLeg 120/40, LowerLeg 150/10, Foot 60/20, Toes 0/0, Hips 180/180.

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("bind-pose input gives identity local rotations")                 // angle_between < 1e-3 rad
TEST_CASE("synthetic arm raise is recovered within 5 degrees")             // from the ground-truth locals of make_motion, no noise
TEST_CASE("a straight leg carries the previous twist")                     // no twist jump > 1° across the straightening frame
TEST_CASE("an over-bent knee is clamped to 150 degrees")
TEST_CASE("FK of the solved rotations reproduces the lifted joints within 1 cm")
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass.
- [ ] **Step 5: Commit** (only on request) — `solve: median bone lengths and swing-twist rotations`

---

### Task 7: Contacts with user overrides

**Files:**
- Create: `src/solve/contacts.h/.cpp`; Modify: `src/project/session.h/.cpp` (command `set_contact`)
- Test: `tests/solve/test_contacts.cpp`, add to `tests/project/test_session.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  enum class Foot : std::uint8_t { left = 0, right = 1 };
  using Contacts = std::vector<std::uint8_t>;   // per frame: bit 0 left foot planted, bit 1 right
  struct ContactOverride { Foot foot; std::uint32_t first, last; bool planted; };
  // A foot is "low and slow" when min(ankle height − 0.039H, toe height) < enter_height and horizontal speed of
  // the lower of the two < enter_speed. Enter at 0.04 m and 0.30 m/s, exit at 0.07 m or 0.50 m/s (hysteresis).
  // Runs shorter than 3 frames are removed (both planted and free runs, planted first). Overrides apply last, in order.
  Contacts detect_contacts(const BodyAnim&, float height_m, std::span<const ContactOverride> overrides);
  }
  // session.h: SessionModel gains std::vector<ContactOverride> contact_overrides;
  // "set_contact", params "<L|R> <first> <last> <0|1>"; first ≤ last else invalid_argument.
  std::unique_ptr<Command> make_set_contact(SessionModel& m, ContactOverride o);
  ```

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("standing feet are planted every frame")
TEST_CASE("walk in place alternates contacts")                     // synthetic, each foot lifts during its swing
TEST_CASE("both feet airborne gives no contact")                   // synthetic jump: zero bits during flight
TEST_CASE("hysteresis and minimum duration stop flicker")          // ankle height 0.04 ± 0.01 m noise → one continuous planted run
TEST_CASE("an override forces a range planted or free")
TEST_CASE("set_contact round-trips through the command log")      // session test; undo restores
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass.
- [ ] **Step 5: Commit** (only on request) — `solve: foot contacts with overrides`

---

### Task 8: Root pinning and foot lock

**Files:**
- Create: `src/solve/foot_lock.h/.cpp`
- Test: `tests/solve/test_foot_lock.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  inline constexpr int kLockBlendFrames = 3;
  // 1. Floor: shift root y so the median planted-foot sole height is 0.
  // 2. Root pinning: during each planted run the root's x/z moves by the negative of the planted ankle's
  //    horizontal drift since the run started (average when both feet are planted), blended in and out over
  //    kLockBlendFrames, so the body stops sliding.
  // 3. Foot lock: two_bone_ik puts each planted ankle on its run-start position at sole height, pole = the
  //    tracked knee, weight ramps 0→1→0 over kLockBlendFrames at run edges; Foot keeps its world rotation.
  BodyAnim lock_feet(const BodyAnim&, const Contacts&, float height_m);
  // Max horizontal ankle drift inside any planted run, metres (quality metric, also used by --eval).
  float foot_skate_m(const BodyAnim&, const Contacts&);
  }
  ```

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("a sliding planted foot is held in place")               // standing with root drift 5 cm/s → foot_skate_m after lock < 0.005
TEST_CASE("lock blends in without a pop")                           // ankle step between consecutive frames at run edges < 2 cm
TEST_CASE("free frames are untouched")                              // locals bit-equal outside runs and blend windows
TEST_CASE("feet stand on the floor after locking")                  // planted ankle y ≈ 0.039H ± 5 mm
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `ctest --preset debug` — Expected: all pass.
- [ ] **Step 5: Commit** (only on request) — `solve: root pinning and foot IK lock`

---

### Task 9: Solve orchestrator, `.chaos` v0 rotation payload, bake

**Files:**
- Create: `src/solve/solve_clip.h/.cpp`; Delete: `src/solve/naive_lift.h/.cpp`, `tests/solve/test_naive_lift.cpp` (cases ported to Task 3)
- Modify: `src/codec/clip_v0.h/.cpp`, `tests/codec/test_clip_v0.cpp`, `docs/format/chaos-container.md` (v0 section), `src/project/analyze.h/.cpp`, `tests/project/test_analyze.cpp`, `fuzz/fuzz_container.cpp` (seed corpus only if the harness needs it)
- Test: `tests/solve/test_solve_clip.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace chaos {
  struct SolveSettings { float height_m = 1.75f; float min_score = 0.3f;
                         std::vector<ContactOverride> contact_overrides; };
  struct SolvedClip { BodyAnim anim; Contacts contacts; };
  struct SolveMetrics { float foot_skate_m; int flips; float jitter_p95_deg; };
  // reject → fill_and_resample → filter_track → taylor_lift → solve_rotations → detect_contacts → lock_feet
  Result<SolvedClip> solve_clip(std::span<const double> times, std::span<const std::optional<Pose2D>> track,
                                const SolveSettings&);
  // flips: frames where any bone's local rotation changes by > 30° from the previous frame.
  // jitter: 95th percentile over bones and frames of |angle(q[f-1],q[f]) − angle(q[f],q[f+1])| in degrees.
  SolveMetrics measure(const SolvedClip&);
  // ClipV0 (codec) revised; SKEL layout u16 = 1 (Phase 1 files fail with unsupported_version; re-bake):
  struct ClipV0 {
    std::vector<std::string> bone_names; std::vector<std::int16_t> parents; std::vector<Vec3> offsets;
    double rate_hz; double start_s;
    std::vector<Vec3> root;                 // per frame
    std::vector<Quat> rotations;            // [frame][bone]
    std::vector<float> confidence;          // [frame][bone]
    std::vector<std::uint8_t> contacts;     // per frame → CNTC chunk (ancillary)
    std::string meta;
    bool operator==(const ClipV0&) const = default;
  };
  }
  ```
- Codec: `SEGM` keeps codec version 0 (raw floats). Chunks: `SKEL` (layout u16, bone count u16, per bone name u16-len + bytes, parent i16, offset 3f), `SEGM` (codec u16 = 0, frames u32, rate f64, start f64, per frame root 3f + bones × (4f quat + f confidence)), `CNTC` (frames u32, bytes), `META`. Decoder rejects non-unit quaternions (|1 − |q|| > 1e-3) and non-finite floats with `invalid_argument`.
- `bake_clip` maps the session (height, subject, contact overrides) to `SolveSettings`, calls `solve_clip`, and fills `ClipV0`. Meta adds `rate_hz=` and `solver=phase2`.

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("synthetic walk solves with planted feet and no flips")          // measure: foot_skate_m < 0.01, flips == 0
TEST_CASE("solve_clip is bit-identical across runs")
TEST_CASE("a one-frame track solves to one frame")                         // bake_demo path
TEST_CASE("rotation clip round-trips bit-exactly")                         // codec
TEST_CASE("a non-unit quaternion is invalid_argument")                     // codec
TEST_CASE("a Phase 1 SKEL layout is unsupported_version")                  // codec
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement**; update `docs/format/chaos-container.md` v0 section to the new layout.
- [ ] **Step 4: Run** `ctest --preset debug` (`--bake` now prints `frames: F joints: <bone count>`; expect `frames: 1 joints: 22` and update the `bake_demo` regex) and the fuzz preset for 60 s — Expected: all pass, fuzz clean.
- [ ] **Step 5: Commit** (only on request) — `solve: phase 2 chain, rotation .chaos v0, bake`

---

### Task 10: Viewer, Contacts panel, `--eval`

**Files:**
- Modify: `src/app/ui/panels.h/.cpp` (FK viewport lines, Contacts panel), `src/app/ui/app_controller.h/.cpp` (`set_contact`), `src/app/main.cpp` (dispatch `--eval`), `src/app/CMakeLists.txt`
- Create: `src/app/eval_cli.h/.cpp`
- Test: `tests/app/test_app_controller.cpp`, `tests/app/test_orbit_camera.cpp` (viewport lines)

**Interfaces:**
- Consumes: `forward_kinematics`, `ClipV0`, `make_set_contact`, `solve_clip`, `measure`.
- Produces:
  ```cpp
  // panels: viewport_lines draws 21 bones (2 vertices each, Hips has none) + 5 end stubs (head top,
  // both hand tips at 0.108H, both toe tips at 0.050H, along the bone's bind aim) + grid; planted feet draw in kLineContact = rgba(60, 200, 230).
  void AppController::set_contact(ContactOverride o);   // command, save, re-bake
  // chaos_app --eval <video> <project_dir> [--height <m>]: analyse or reuse cache, solve, print
  //   "frames: F skate_cm: X flips: N jitter_p95_deg: J" and exit 0; errors as "error: code: msg", exit 1.
  int run_eval(int argc, char** argv, const PoseModelPaths& models);
  ```
- Contacts panel: two rows (Left, Right); each shows whether the current frame is planted and has a frame range (first, last; default = the contiguous run around the playhead) with "Plant" and "Free" buttons calling `set_contact`.

- [ ] **Step 1: Write the failing tests**
```cpp
TEST_CASE("viewport lines for a rotation clip draw every non-root bone")    // 21·2 + 5·2 + 44 grid vertices
TEST_CASE("planted feet draw in the contact colour")
TEST_CASE("controller set_contact re-bakes with the override")              // demo image: plant L frame 0 → clip.contacts[0] bit 0 set
```
- [ ] **Step 2: Run** — Expected: build fails.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `ctest --preset debug`; run the app 5 s on MoltenVK and KosmicKrisp — Expected: all pass, no validation messages.
- [ ] **Step 5: Manual (owner):** record the evaluation set — landing, throw, catch, jump, crouch, ~5 s each, static camera, full body — and run `--eval` on each. Expected: `skate_cm ≤ 1.0`, `flips: 0`, `jitter_p95_deg ≤ 3.0`; skeleton plays with feet planted. Tune `kBodyCutoffHz`/`kEndCutoffHz` and contact thresholds only if a clip misses; record any change as a ruling.
- [ ] **Step 6: Commit** (only on request) — `app: rotation playback, contacts panel, --eval`

---

## Phase 2 done when

- `ctest --preset debug` passes from a clean build; `bake_demo` passes; fuzz preset 60 s clean.
- Every evaluation clip meets `skate_cm ≤ 1.0`, `flips: 0`, `jitter_p95_deg ≤ 3.0` (spec §15: "Feet planted; stable angles on the evaluation set").
- Re-baking the same project twice gives byte-identical `.chaos` files.

## Calls made in this plan (owner to check)

- Body only: 22 bones. The 30 finger bones join when RTMW hand points arrive (phase 4/5); readers ignore missing fingers.
- One Euro preview filter skipped: preview and bake use the same Butterworth chain; add One Euro only if live preview during analysis is built.
- Taskflow parallel solving (spec §7.2) deferred to the perf pass; clips are short and the chain is linear time.
- Spine bends are not observable from Halpe-26; Spine/Chest/UpperChest sit on the hips→neck line.
- Root depth (Z) stays 0 under weak perspective; walking toward the camera shows as scale, which phase 4's pinhole refinement corrects.
