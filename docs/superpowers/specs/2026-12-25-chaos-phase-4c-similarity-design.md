# Phase 4c: similarity scores, Refine and auto-tune — design

Date: 2026-12-25. Parent spec: `2026-12-08-chaos-engine-design.md` §9.3. Where the two differ, this document wins and
the parent spec is updated during the build.

## Intent

The owner turns video into animation for their own rig. Today they judge the result by eye. This phase tells them how
well each frame matches the video, shows where it is weak, and improves the match with one button. Reason: weak frames
should stand out so that correction time (phase 5) goes where it matters.

## Goals

- A per-frame score against the video, for the solved motion and for the user's rig.
- A score timeline, coloured good to bad. Clicking it moves playback to that frame.
- **Refine**: an undoable switch that moves joint angles so the pose lands on the 2D points seen in the video. It keeps
  its result only when the result is better.
- **Auto-tune**: one button that picks the best Hold still value for this clip.

Done when scores show on the rig's clip (parent spec §15), and Refine lowers the 2D error on `Landing.mp4` and
`test.mp4` within the limits under "Keep or reject".

## Non-goals

- Dynamic time warping. It is only for clips that are not frame-locked; it moves to phase 5 with key poses.
- Hand-editing poses, new detections, or re-running the networks.
- Refining on the rig's own proportions. Refine works on the capture skeleton; the rig follows through retargeting.
- Scoring bones with no 2D joint of their own (spine chain, neck, head). Refine does turn them, to bring the shoulders
  into place: a median 11° in world space for upper chest, neck and head on Landing.mp4, 3.4° on test.mp4. (Corrected
  2026-12-25: this said they would not be refined.)

## Anti-goals

- A score that looks good while the motion looks worse: scores never use the 2D error alone to accept a change.
- The same project giving different output on two bakes.
- A frozen window while solving.

## Constraints

- Ceres 2.2.0 and Eigen 3.4.0 only, from their official repositories (owner approved, 2026-12-25), pinned by full
  commit: Ceres `85331393dc0dff09f6fb9903ab0c4bfa3e134b01`, Eigen `3147391d946bb4b6c68edd901f2add6ac1f31f8c`.
  Ceres is built static with miniglog, Eigen sparse, and no SuiteSparse, LAPACK, Accelerate or CUDA.
- Ceres and the solver source file compile with `-O2` in the debug build too. Measured with sanitizers on 51 frames:
  18 s at `-O0`, 1.4 s at `-O2`. Ceres prints to stderr by default; it must be silent.
- One solver thread, so results repeat exactly.
- The detections cache format does not change. Old projects work without re-analysis.
- Single-purpose functions; MVC split; every user edit is a logged, undoable command.

## Approaches

- **A. Ceres (chosen by the owner).** Handles the sparse problem and robust losses; the parent spec already names it.
  Costs two dependencies.
- B. Own Levenberg–Marquardt solver. No download, but more code to write and prove.
- C. Scores only. Smallest, but shows problems without fixing any.

## What the trial showed

A throwaway program ran Refine on two cached clips (one camera shot each). Error is the median 2D distance as a
percentage of the person's box size (the longer side of the 2D box), over 14 joints: shoulders, elbows, wrists, hips,
knees, ankles and big toes, where the 2D score is at least 0.3.

| | Landing, 51 frames | test.mp4, 303 frames |
|---|---|---|
| 2D error, before → after | 3.76 → 1.11 | 1.54 → 0.96 |
| Jitter p95 (deg), before → after | 2.08 → 2.21 | 2.37 → 2.37 |
| Foot skate, flips after | 0 cm, 0 | 0 cm, 0 |
| Known-answer test, 3D error (cm) | 8.3 → 2.4 | 7.2 → 4.3 |
| Time, one thread, release | 0.7 s | 3.4 s |

The known-answer test disturbed a solved clip by smooth errors, added 2D noise with 3% outliers, and measured how close
Refine came back. Two runs gave identical results. Drawn on the video, the refined limbs lie on the body where the
current pose is visibly off (Landing: raised arm, kneeling leg).

Limits of this evidence: one camera cannot see depth, and on Landing refined limb directions differ from the network's
3D by a median 10° (p90 26°). Clips with cuts or a moving camera were not tried.

Hold still: Refine lets bones that Hold had frozen drift a little (per frozen run: median 0.1° to 0.8°, p90 about 3°,
worst 6.9°). Holding them again after Refine was tried and is worse: on test.mp4 error 0.96 → 1.18, jitter 2.37 → 2.60.

## Design

### Camera (`solve`)

`fit_camera(track) -> Result<Camera>` recovers focal length and image centre by linear least squares from the cached 3D
and 2D keypoints of the subject (joint score ≥ 0.6). One focal length and centre per clip, also
across cuts, because the network always assumes the same ones. Too few points (under 50) is an error: the UI
then says scores are unavailable, and Refine is off. Camera translation is per frame, because root pinning moves the
root and the camera may move; it is found by a small least-squares fit.

### Scores (`solve`)

Per frame, against the video ("Video match"):

- 2D error: mean over the 14 joints above, in pixels and in % of box size.
- Joint position error in cm against the network's 3D, after Procrustes alignment.
- Bone direction difference and elbow/knee bend difference in degrees against the network's 3D.
- Foot contact agreement: planted feet that hold still.

Per frame, rig against the video ("Rig match"). Comparing the rig with the solved clip would always read about 100,
because retargeting copies the bone directions. So the rig is compared with the video, with measures that do not depend
on body proportions:

- Limb direction in the image: each mapped arm and leg bone of the rig is projected with the frame's camera and compared,
  in degrees, with the line between its two detected 2D joints. Longer 2D limbs weigh more, because a limb pointing at
  the camera has no clear direction.
- Foot slide: how far a planted foot moves on the rig from where it landed, in cm at the subject's scale.

Each row has one 0–100 number: Video match = 100 × (1 − 2D error % / 8), Rig match is the lower
of 100 × (1 − limb direction difference / 30°) and 100 × (1 − foot slide / 10 cm), all clamped. The other measures are shown as numbers only. The network's 3D does not enter Video
match, because the trial shows it can be the wrong one. A frame without the subject has no score and is drawn grey.

### Refine (`solve`)

Runs per camera shot over the whole shot, inside `solve_clip` after foot lock:

1. Unknowns per frame: a small rotation change per bone, a root offset, the camera translation.
2. Terms: 2D distance per joint, weighted by joint score, with a robust loss; a pull toward the current pose; smoothness
   of the *change*, so fast real motion is not flattened; planted ankles stay where foot lock put them.
3. Afterwards: joint limits, foot lock again, unseen bones rested again. Hold still is not repeated (see the trial).

Starting values from the trial: pull 8°, smoothness 1° and 5 mm per frame², 2D unit 1.5% of box, Cauchy loss 1.5, planted
ankles 1 cm, 30 iterations at most. A shot longer than 300 frames is solved in pieces of 300 that overlap by 30 and are
blended, to bound memory (the trial peaked at about 400 MB for 303 frames). The pieces were not tried. This replaces the parent spec's 30-frame windows.

**Keep or reject**, per shot, compared with the unrefined shot. Keep only if median 2D error falls, jitter p95 rises by
no more than 10% (or 0.1° if that is larger, so near-still clips are not rejected), foot skate by no more than 0.2 cm, and flips do not rise. Otherwise the shot stays unrefined, and the
status bar says how many shots were kept.

### Auto-tune (`project`)

Tries Hold still at 0, 2, 4, 6, 8, 10, 14 and 20 degrees with the current Refine setting, in that order. Lowest cost
wins: median 2D error % + 0.5 × jitter p95 (deg) + 0.5 × foot skate (cm) + flips. Ties keep the user's value. Hold still is the
only solver setting the user has, so this is the whole search. Expect small gains: in the trial's clips Hold changed the
2D error by 0.2 points at most.

### Session, UI and CLI

- Session field `refine` (default off) with command `set_refine 0|1`. Auto-tune issues one ordinary `set_hold_deg`, so
  undo and replay need nothing new. Clip meta gains `refine=0|1`.
- When Refine is on, a bake runs on the worker thread with progress and cancel; the old clip stays visible until the new
  one is ready. The edit itself is saved before the bake starts, as today. Cancel keeps the edit and the old clip, marks
  the clip out of date in the status bar, offers Bake again, and refuses export until a bake finishes. Undo also works.
- Subject window: a Refine checkbox and an Auto-tune button.
- Playback window: two strips under the time slider, Video match and Rig match (the latter with a rig loaded), one
  coloured cell per frame, red to green with the number on hover, so colour is not the only cue. Click or drag seeks.
  Below them: this frame's measures and the clip averages.
- CLI: `--bake … --refine 0|1`; `--eval` also prints the clip averages.

### Error handling

A failed or non-converging solve is never an error for the bake: the shot stays unrefined and the log says why.

### Tests

Known-answer Refine test on synthetic motion; repeat-run equality; rejection when the 2D points are garbage; two shots
with the person placed differently; camera fit against a known camera; each measure on a hand-made case; command undo, redo and
replay; Auto-tune picks a known best; a bake with Refine off is unchanged except for the new meta line.

## Build order

1. Camera, scores, timeline. 2. Ceres and Refine. 3. Auto-tune, CLI, documents.

## Calls made without the owner (please check)

- Scores follow the 2D points, not the network's 3D, when the two disagree.
- Refine is off by default and may raise jitter by up to 10%.
- Dynamic time warping waits for phase 5.
- Joint angles are compared at elbows and knees only; the video gives no other joint angles.
- A cancelled bake blocks export until the clip is baked again.

## Left to the builder

File split, exact weights (keep the trial's error, jitter and skate results or better), colours, wording, the two Rig match scales (30° and 10 cm are not measured), and how the
worker thread carries a bake result next to its current detection result.
