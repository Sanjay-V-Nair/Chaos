# Algorithmic Motion Cleanup, IK and Retargeting (no ML)

Scope: turning noisy per-frame tracked joint positions into clean animation on a game humanoid rig, using only non-learned algorithms. Items under "Inferences" that are not tied to a cited finding come from general domain knowledge and were not verified against a source in this session. Treat them as such.

## 1. Filtering and smoothing noisy joint data (One Euro, Butterworth, Savitzky-Golay, Kalman, outlier rejection, gap filling)

### Takeaway
For live or causal use, the One Euro filter is the standard low-cost choice: two tunable parameters, tuned with a simple two-step procedure. For offline cleanup, a zero-lag (forward-backward) 2nd-order Butterworth low-pass at about 6 Hz is the biomechanics default. Correct the cutoff for the dual pass. Fill gaps with a cubic or quintic spline when the gap is short, and with a rigid-body fill from three neighbouring markers or joints when it is long.

### Cited Findings
- One Euro filter: a speed-adaptive low-pass filter. The cutoff rises with signal speed, so it gives low jitter when the signal is slow and low lag when it is fast. Parameters are `fcmin`/mincutoff (must be > 0; lowering it reduces jitter but adds lag) and `beta` (raising it reduces lag during fast motion). — [Casiez, 1€ Filter site](https://gery.casiez.net/1euro/)
- One Euro tuning procedure:
  1. Set beta = 0 and fcmin around 1 Hz.
  2. Hold the tracked part still or move it slowly, and adjust fcmin until jitter is acceptable.
  3. Move fast and raise beta until lag is acceptable. Find beta's order of magnitude first by trying values like 0.001 or 0.0001 and stepping by factors of 10, because beta depends on data units.
  4. If there is lag at high speed, raise beta. If there is jitter at low speed, lower fcmin.
  — [Casiez, 1€ Filter site](https://gery.casiez.net/1euro/)
- The site does not list dcutoff (the cutoff for the derivative filter) in its text; the algorithm itself is shown only as an image. — [Casiez, 1€ Filter site](https://gery.casiez.net/1euro/)
- Butterworth: the conventional default for marker displacement data is Winter's second-order zero-lag Butterworth at 6 Hz. That default was established on 60 fps TV-camera digitised data, and a 2021 technical note argues it should be revisited (it proposes a 6th-order filter with a cadence-adapted cutoff). — [Rácz & Kiss technical note (Bohrium summary)](https://www.bohrium.com/paper-details/marker-displacement-data-filtering-in-gait-analysis-a-technical-note/812004737929969664-4008)
- Dual-pass correction: a forward-backward (filtfilt) pass sharpens the effective response, so the design cutoff must be adjusted by C = (2^(1/npasses) − 1)^0.25. That is 0.802 for 2 passes. — [Duarte, BMC Residual Analysis notebook](https://nbviewer.jupyter.org/github/BMClab/BMC/blob/master/notebooks/ResidualAnalysis.ipynb)
- Choosing the cutoff:
  - Winter's residual analysis picks the cutoff from the residual between raw and filtered data, but it tends to oversmooth. — [Duarte, BMC notebook](https://nbviewer.jupyter.org/github/BMClab/BMC/blob/master/notebooks/ResidualAnalysis.ipynb)
  - In one running study, residual analysis gave an optimum of 10 Hz, while frequency analysis (99% signal power) gave 25 Hz. The choice of method changes the answer a lot. — [PMC3916920](https://pmc.ncbi.nlm.nih.gov/articles/PMC3916920)
- Gap filling, Vicon Nexus:
  - **Spline Fill** is cubic spline interpolation. It is best when there are good frames on both sides of the gap. Its "Maximum gap length" defaults to 100 frames. — [Vicon Nexus 2.15 help: Fill gaps](https://help.vicon.com/space/Nexus215/11381392.md)
  - **Pattern Fill** copies the shape of a similar marker's trajectory. Use it only when a suitable similar trajectory exists. — [Vicon Nexus help](https://vicon-help.atlassian.net/wiki/spaces/Nexus215/pages/11381392/Fill+gaps+in+trial+data)
  - **Rigid Body Fill** is for markers with a rigid or semi-rigid relationship. It uses three other complete trajectories on the same segment to estimate the missing one. — [Logemas guide](https://logemas.freshdesk.com/support/solutions/articles/43000033157-trajectory-gap-filling); [Vicon Nexus help](https://vicon-help.atlassian.net/wiki/spaces/Nexus215/pages/11381392/Fill+gaps+in+trial+data)
  - Nexus 2 also offers a Woltring quintic spline, which refuses to fill when there are too few surrounding frames. Manual mode needs at least 10 valid frames around the gap. — [Vicon FAQ: gap filling algorithms in Nexus 2](https://www.vicon.com/support/faqs/what-gap-filling-algorithms-are-used-nexus-2/)
  - One push-recovery study used spline fill only for gaps under 20 frames. That limit was the researchers' own choice, not a Nexus setting. — [arXiv 1810.09178](https://arxiv.org/pdf/1810.09178)

### Inferences
- From general knowledge (not verified this session), the One Euro equations are:
  - smoothing factor α = 1 / (1 + τ/Te), with τ = 1/(2π·fc) and Te = sample period;
  - adaptive cutoff fc = mincutoff + beta·|filtered derivative|;
  - the derivative is low-passed with dcutoff, which is commonly set to 1 Hz in reference implementations.
- Apply One Euro per coordinate of each joint position, before solving rotations. A second, lighter pass on rotations is optional.
- Sample rates for a hobby pipeline are typically 30–60 fps. A 6 Hz zero-lag Butterworth is a sensible offline starting point for body joints. Hands and feet during fast actions may need 10–15 Hz to avoid flattening impacts, consistent with the 10–25 Hz range reported for running above.
- Savitzky-Golay, Kalman and RANSAC: no source was fetched for these. From general knowledge:
  - Savitzky-Golay (a local polynomial fit, e.g. 2nd–3rd order with a 7–15 frame window) preserves peaks better than a Butterworth. It is offline or fixed-delay only.
  - A constant-velocity or constant-acceleration Kalman filter per joint gives causal smoothing plus a residual you can gate on to reject outliers. It costs more tuning (process and measurement noise) than One Euro for similar quality.
  - A sliding median (3–5 frames), or rejecting a frame when a joint jumps more than k·σ or breaks bone length by more than X%, is the cheapest spike rejection. Mark rejected frames as gaps and fill them.

### Gaps
- No fetched source documented Savitzky-Golay window and order recommendations for mocap, Kalman noise settings for joint tracking, or RANSAC used for per-joint outlier rejection.
- The One Euro default parameter values and the dcutoff role were not visible in fetched text; the algorithm is shown only as an image on the site, and the CHI 2012 paper was not fetched.
- No documented maximum gap length was found for Vicon's Pattern Fill or Rigid Body Fill.

## 2. Foot contact detection, foot locking, foot-skate removal, ground plane

### Takeaway
The standard non-ML contact detector marks a foot (ankle and toe joints) as in contact when its speed is below a velocity threshold and its height is below a height threshold. The thresholds are not universal: they must be tuned to frame rate, units and motion type. The heuristic also assumes a known ground height. Classic cleanup locks the foot during contact with a closed-form IK and blends at plant on/off. Allowing small limb-length changes during cleanup was perceptually preferred over more complex fixes.

### Cited Findings
- NVIDIA Kimodo's open implementation labels contact per side when two conditions both hold for the ankle and toe joints: speed below `vel_thres` (velocity already divided by dt) and global y below `height_thresh`. Both thresholds are required arguments with no defaults. — [Kimodo feet.py](https://research.nvidia.com/labs/sil/projects/kimodo/docs/_modules/kimodo/motion_rep/feet.html)
- The UnderPressure paper makes two criticisms of the heuristic. Optimal thresholds "are not universal and must be manually tuned" for each motion type, body shape and contact location. The heuristic also requires a known terrain height map, so it fails on uneven or inclined ground. (The paper's own solution is learned and is out of scope here.) — [Mourot et al., UnderPressure, arXiv 2208.04598](https://arxiv.org/pdf/2208.04598)
- Kovar, Schreiner and Gleicher (SCA 2002) clean up footskate with a carefully designed closed-form IK solver, which gives continuous output from continuous input. Blending handles the discontinuous moments where footplant constraints switch on and off. — [Footskate Cleanup for Motion Capture Editing](https://research.cs.wisc.edu/graphics/Gallery/kovar.vol/Cleanup)
- The method allows bone lengths to change slightly where the alternative would be sharp joint-rotation changes; meshes hide the length change. — [UW course summary](https://research.cs.wisc.edu/graphics/Courses/777-s2006/TextWeb/Summaries/Week04/gregc-footskate.txt)
- A BSD-style footskate solver library from Gleicher's group is available. — [Footskate Solver](https://research.cs.wisc.edu/graphics/Gallery/FootskateSolver)
- A 2011 perceptual study found viewers preferred a simple limb-lengthening approach over a more complex approach using IK fixes plus trajectory smoothing. — [Perceptual evaluation of footskate cleanup, SCA 2011](https://unpaywall.org/10.2312%2FSCA%2FSCA11%2F287-294)
- Foot skating is measured as the horizontal speed of the foot during stance. — [RoboMoCap, arXiv 2611.10994](https://arxiv.org/pdf/2611.10994)

### Inferences
- A practical recipe from general knowledge, with thresholds to tune on your own data:
  1. Compute foot joint speed from smoothed positions.
  2. Mark contact when speed < ~0.2–0.5 m/s and height < ~3–8 cm above the estimated ground. Use the ankle and toe separately to get heel-strike and toe-off.
  3. Add hysteresis (different on and off thresholds) plus a minimum contact duration of about 3–5 frames to remove flicker.
  4. During each contact interval, pin the foot target to the mean (or first-frame) contact position.
  5. Solve the leg with analytic two-bone IK.
  6. Blend the IK weight over about 3–6 frames at plant start and end.
- Ground plane: for flat ground, take a low percentile (e.g. the 5th) of foot-joint heights across frames that are in contact, or across all frames. A RANSAC plane fit on contact-frame foot positions handles tilted capture setups. These come from general practice; no source was fetched.

### Gaps
- No primary source gave concrete published threshold values for velocity and height contact detection.
- No GDC talk on foot locking was fetched.
- No source on ground-plane estimation from mocap was fetched.

## 3. Positions to rotations: bone frames, swing-twist, missing twist, bone lengths, joint limits

### Takeaway
Bone directions taken from joint positions fix only the swing (2 DoF) of each joint. Twist about the bone axis is not observable, so it needs a third reference point, such as a neighbouring joint that defines a plane (for example hip-knee-ankle, or shoulder-elbow-wrist), or the rest-pose frame. Swing-twist decomposition is the standard tool for separating these components and for applying joint limits.

### Cited Findings
- Swing-twist decomposition splits a rotation into two parts. The swing moves the reference bone axis to its new direction: its axis is the normalized cross product of the rest and current bone vectors, and its angle comes from their dot product. The twist is the remaining rotation about the bone axis, recovered as q_t = q·q_s⁻¹, or with the order reversed in some conventions. — [Swing-twist decomposition in Clifford algebra, arXiv 1506.05481](https://arxiv.org/pdf/1506.05481)
- Outgoing bone directions constrain swing but do not determine axial twist. Work that starts from positions alone must add a twist reference or estimate twist separately. D3L, for example, represents each joint rotation as a 2-DoF bone direction plus a 2-DoF twist direction. — [D3L, arXiv 2306.06406](https://arxiv.org/pdf/2306.06406)
- Joint limits: swing and twist can each be converted to an exponential map for limit modelling. — [Murthy et al. (via search summary), arXiv 2111.13907](https://arxiv.org/pdf/2111.13907)
- Herda et al. build quaternion-field joint limits from optical mocap range-of-motion data. — [Herda et al. 2005](https://people.csail.mit.edu/rurtasun/publications/HerdaUF05.pdf)

### Inferences
- A standard construction from general knowledge, for each bone:
  1. Take the primary axis a = normalize(child − joint).
  2. Pick a secondary hint vector h: the limb plane normal from three points, e.g. cross(upper, lower) for the elbow or knee; for the spine and hips, the vector between the left and right hips or shoulders.
  3. Build an orthonormal frame with b = normalize(cross(a, h)) and c = cross(a, b), and turn it into a quaternion.
  4. Express the result relative to the rest-pose (T-pose) frame: local = inverse(parentWorld)·world·inverse(restLocalOffset).
  - Unity's `Quaternion.LookRotation(forward, up)` does this frame construction in one call.
- Degenerate cases: when the limb is nearly straight, the cross product goes to zero. Fall back to the previous frame's hint, or to the parent's frame, and smooth the twist over time. Hands and feet need extra points (finger base, toe, heel) to get roll. Without them, keep the twist from the rest pose or from the parent.
- Bone-length enforcement:
  - Compute each bone's length as the median over the whole capture (or the target rig's lengths).
  - Each frame, walk the chain from root to tips and re-place each child at parent + length·direction.
  - Rebuilding the skeleton from rotations applied to the target rig enforces lengths implicitly. This is simpler and is the usual approach.
- Joint limits: clamp twist to a range, e.g. forearm ±90°. Clamp swing to a cone, or to an elliptical cone per axis. Knee and elbow hinge: project onto the hinge axis and clamp to about 0–150°.

### Gaps
- No fetched primary source gives a worked "positions to local rotations" algorithm aimed at game rigs. No vetted joint-limit ranges per joint were fetched, apart from Unity's per-muscle defaults (see section 5).

## 4. IK solvers: two-bone analytic, CCD, FABRIK, Jacobian methods, full-body IK

### Takeaway
- Analytic two-bone IK with a pole vector (hint) is the cheapest and most stable solver for arms and legs, and it is what Unity Animation Rigging's TwoBoneIK provides.
- FABRIK suits longer chains (spine, neck, tails). It works in position space, converges in few iterations, and handles multiple end effectors. Rotation limits reduce its stability.
- Damped least squares (DLS) is the robust Jacobian choice near singularities. The pseudoinverse needs clamping, and the transpose converges slowly with multiple effectors.
- Full-body solvers (Final IK FBBIK, Unreal Full Body IK) wrap these to reconstruct a body from a few effectors.

### Cited Findings
- Unity Animation Rigging Two Bone IK:
  - The chain is Root, Mid, Tip, plus a Target and an optional Hint (pole) that sets the bend direction.
  - Weights, all 0–1 and blended linearly: overall Weight, Target Position Weight, Target Rotation Weight, Hint Weight.
  - "Maintain Target Offset" keeps the Tip's initial offset from the Target.
  - "Auto Setup from Tip Transform" creates the Target and Hint.
  - The docs give no cost figure.
  — [Unity Animation Rigging 1.3 Two Bone IK](https://docs.unity3d.com/Packages/com.unity.animation.rigging@1.3/manual/constraints/TwoBoneIKConstraint.html)
- Jacobian methods (Buss survey):
  - **Jacobian transpose:** cheap and simple, but converges very slowly with multiple end effectors.
  - **Pseudoinverse:** gives the least-squares-best step, but must be clamped near singularities to prevent very large joint changes.
  - **DLS:** Δθ = Jᵀ(JJᵀ + λ²I)⁻¹e. Its SVD filter factor is σ/(σ² + λ²) instead of 1/σ, so it behaves like the pseudoinverse away from singularities and stays smooth near them.
  - **SDLS (selectively damped least squares, Buss & Kim):** damps each singular vector separately, converges in fewer iterations, and needs no ad hoc damping constant.
  — [Buss, Introduction to IK with Jacobian Transpose, Pseudoinverse and DLS (2009)](https://mathweb.ucsd.edu/%7esbuss/ResearchWeb/ikmethods/iksurvey.pdf); [Buss & Kim SDLS](https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/SdlsPaper.pdf)
- FABRIK (Aristidou & Lasenby 2011, extended in 2016):
  - Avoids rotation angles and matrices. It finds joint positions as points on lines, in alternating forward and backward passes.
  - Claimed to converge in few iterations at low cost.
  - The 2016 extension adds constraints, closed loops and multiple end effectors.
  - The project page gives no formal ms-per-iteration benchmark, and notes that iteration counts are not equivalent to computational cost.
  — [Aristidou FABRIK page](https://www.andreasaristidou.com/FABRIK.php)
- Final IK's FABRIK component:
  - Usually needs fewer iterations than CCD but is slower per iteration, especially with rotation limits.
  - Each rotation limit "decreases the stability and continuity of the solver".
  - The chain cannot branch.
  - `maxIterations` caps iterations per frame. `tolerance` stops early; at 0, the solver always runs to maxIterations.
  — [Final IK docs: FABRIK](http://www.root-motion.com/finalikdox/html/page6.html)
- Final IK FullBodyBipedIK:
  - Maps a biped onto a low-resolution multi-effector rig, solves it, and maps the result back. Runs in LateUpdate, after animation.
  - Effectors: hands and feet (position and rotation), shoulders and thighs (position only), and a body effector that can drag the thighs.
  - Pull, reach and push trade off which effectors win. Reach defaults to 0.05.
  - Performance tips: set iterations to 0 or weight out the solver when the character is off-screen; use 2 spine bones (the fastest option); keep reach and spine twist at 0 when unused.
  — [Final IK docs: FullBodyBipedIK](http://www.root-motion.com/finalikdox/html/page8.html)
- Unreal: IK goals on retarget chains run solvers after retargeting to stabilise limbs. Op-stack entries have per-op LOD thresholds, and "Profile Ops" shows per-op runtime. — [UE IK Rig Animation Retargeting](https://dev.epicgames.com/documentation/en-us/unreal-engine/ik-rig-animation-retargeting-in-unreal-engine)

### Inferences
- Analytic two-bone IK (general knowledge): about 2 law-of-cosines evaluations plus a few cross products. It is O(1), costs microseconds, is deterministic, and has no convergence issues. Clamp the target distance to (upper + lower)·0.999 to avoid snapping straight, and use the pole or hint to fix the bend plane.
- CCD (general knowledge): simple, but tends to curl the joints near the end of the chain and needs many iterations (around 10–50) on long chains.
- Recommended split for a tracked-position pipeline:
  - analytic two-bone IK for each limb, with the pole taken from the tracked elbow or knee position;
  - FABRIK, or simply direct per-bone rotation, for the spine and neck;
  - no general Jacobian solver unless you need many simultaneous soft constraints.
- Sparse-effector reconstruction (head plus two hands, VR style) is where FBBIK-style solvers earn their cost. If all joints are tracked, a full-body solver is unnecessary: per-bone rotations plus two-bone IK for foot locking suffice.

### Gaps
- No fetched source gave measured per-solve timings (µs) comparing analytic, CCD, FABRIK and DLS on a humanoid.
- The specific λ recommendation in Buss's survey text was not extracted.
- The Unreal Full Body IK solver docs were not fetched.

## 5. Retargeting: Unity Humanoid (Avatar, muscle space) and Unreal IK Retargeter; proportions and root motion

### Takeaway
Unity Humanoid retargets through a normalized "muscle space": per-muscle ranges, plus a body position and rotation normalized by the avatar's human scale. The usual runtime path is `HumanPoseHandler.GetHumanPose` on the source followed by `SetHumanPose` on the target. Unreal's IK Retargeter maps named bone chains between two IK Rigs, aligns their retarget poses (T-pose or A-pose), transfers pelvis motion proportionally, and optionally runs IK goals afterwards to fix contacts.

### Cited Findings
- Unity muscles:
  - The Avatar maps bones to Muscles with editable range limits. For example, Head-Nod and Head-Tilt default to −40°..40°.
  - Translate DoF is off by default (rotation-only). Enabling it for Chest, UpperChest, Neck, the upper legs and shoulders adds an extra retargeting step and extra cost.
  — [Unity Manual: Muscle definitions](https://docs.unity.com/en-us/engine/current/manual/animation-section/animation-mecanim/avatar-creationand-setup/muscle-definitions)
- `Animator.humanScale` is read-only. It returns the humanoid avatar's scale relative to Unity's Default Avatar, and 1 for generic rigs. — [Unity ScriptReference: Animator.humanScale](https://docs.unity.com/en-us/engine/current/script-reference/unityengine/animator/humanscale)
- `HumanPoseHandler` (implements IDisposable) creates, reads and writes a `HumanPose` for an avatar skeleton. Its constructor takes an Avatar plus a root Transform or a list of joint paths, and its methods include GetHumanPose and SetHumanPose. — [Unity ScriptReference: HumanPoseHandler](https://docs.unity.com/en-us/engine/current/script-reference/unityengine/humanposehandler)
- Unreal IK Retargeter:
  - Source and target IK Rigs define Retarget Chains (Start Bone and End Bone). Chains are matched by fuzzy name match, and Auto Create Retarget Chains can build them.
  - "Set Pelvis" lets root motion transfer proportionally.
  - Retarget poses are aligned (T-pose vs A-pose). Auto Align offers Direction, Local or Global Rotation Axes, or Mesh. "Snap Character to Ground" fixes vertical height.
  - An op stack evaluates top-down with per-op LOD. IK goals with solvers run after retargeting.
  - Speed planting, stride warping and Blend to Source are named as reasons to add IK goals, but not detailed on this page.
  — [UE IK Rig Animation Retargeting](https://dev.epicgames.com/documentation/en-us/unreal-engine/ik-rig-animation-retargeting-in-unreal-engine)

### Inferences
- The HumanPose fields are `bodyPosition`, `bodyRotation` and `muscles[]`, and bodyPosition is normalized by human scale. This comes from general knowledge and could not be verified on the fetched overview page.
- A practical Unity path for a hobbyist:
  1. Solve rotations onto a single "capture skeleton" set up as a Humanoid Avatar in T-pose.
  2. Retarget onto any game character with GetHumanPose/SetHumanPose, or by baking a humanoid .anim clip.
  3. Unity then handles proportions, hips height and root-motion scaling through human scale.
  4. Run foot-lock IK after retargeting, because a change in proportions reintroduces skating.
- Manual retargeting without engine support (general knowledge):
  1. Copy local rotations relative to the rest pose (target_local = target_rest · inverse(source_rest) · source_local) after aligning both rest poses.
  2. Scale hips or root translation by target_leg_length / source_leg_length, using the hip-to-ground height in the rest pose.
  3. Run leg IK to the scaled foot-contact positions.
- If the source rest pose is not a true T-pose, calibrate on a captured T-pose frame. This is the most common source of systematic retargeting offset.

### Gaps
- Unity's exact formula for hips or root-motion scaling (human scale versus leg length) was not confirmed from documentation.
- The details of Unreal's FK chain rotation and translation modes and of the "Pelvis Motion" op were not on the fetched page (they are on the Retargeting Operation Stack page, which was not fetched).
- MotionBuilder and HumanIK retargeting docs were not fetched.

## 6. Spring / second-order dynamics for runtime smoothing (t3ssel8r)

### Takeaway
t3ssel8r's second-order system is parameterized by frequency f, damping ζ and initial response r. It maps to k1 = ζ/(πf), k2 = 1/(2πf)², k3 = rζ/(2πf), and is integrated with semi-implicit Euler. With variable dt, k2 must be clamped to max(k2, dt²/2 + dt·k1/2, dt·k1) to stay stable without jitter. Large timesteps otherwise make it explode.

### Cited Findings
- Constants and update, as given in a community port of the video:
  - k1 = z/(π f), k2 = 1/(2π f)², k3 = r·z/(2π f).
  - Each step: xd = (x − x_prev)/dt; k2_stable = max(k2, dt²/2 + dt·k1/2, dt·k1); y += dt·yd; yd += dt·(x + k3·xd − y − k1·yd)/k2_stable. Position is updated before velocity (semi-implicit Euler).
  — [metaphore gist (port of t3ssel8r)](https://gist.github.com/metaphore/51aa5bfb699365f7701cfb38f402cd3d)
- Stability depends on the system frequency relative to the update frequency, and FixedUpdate alone does not guarantee it. With large timesteps, "the position quickly explodes outwards". — [Hackaday summary](https://hackaday.com/2022/06/30/a-math-based-personality-for-games); [search summary of the t3ssel8r write-up](https://www.patreon.com/posts/procedural-video-82487305)
- The k2 clamp appears in community ports (Java and Godot), not confirmed as t3ssel8r's own code. — [Andicraft gist](https://gist.github.com/Andicraft/ab605dda924a0321e755abf8f573ebd7); [metaphore gist](https://gist.github.com/metaphore/51aa5bfb699365f7701cfb38f402cd3d)
- Source video: "Giving Personality to Procedural Animations using Math" by t3ssel8r. — [Hackaday](https://hackaday.com/2022/06/30/a-math-based-personality-for-games)

### Inferences
- Parameter meaning (general knowledge):
  - f: response speed in Hz.
  - ζ: damping. ζ = 0 never settles, 0 < ζ < 1 overshoots, and ζ ≥ 1 approaches without overshoot.
  - r: initial response. r = 0 starts slowly, r = 1 responds immediately, r > 1 overshoots at the start, and r < 0 anticipates.
- Typical smoothing choice for joints or IK targets: f ≈ 2–5 Hz, ζ ≈ 0.7–1.0, r ≈ 0–1.
- Use the system on IK targets, the root, or look targets (vectors), not directly on quaternions. For rotations, run it on the target direction vectors, or apply a damped slerp toward the target.
- It is a causal filter with some lag, like One Euro. Use One Euro to denoise the raw signal, and the second-order system where you want "character" (overshoot or anticipation) in procedural motion.

### Gaps
- The t3ssel8r video and write-up were not accessed directly, and the pole-zero matching variant was not documented in fetched sources.

## 7. Minimum-complexity pipeline for a hobbyist

### Takeaway
A small, robust pipeline:
1. Spike rejection plus short-gap spline fill.
2. One Euro on positions; offline, a zero-lag 6–10 Hz Butterworth is the alternative.
3. Bone-length normalization.
4. Per-bone rotations from position frames, with a twist reference from three points.
5. Engine humanoid retargeting.
6. Velocity and height foot-contact detection with hysteresis.
7. Analytic two-bone IK foot locking with blended weights.

Everything else (full-body solvers, Jacobian IK, Kalman filters) is optional.

### Cited Findings
- One Euro needs only two parameters, tuned with a simple procedure. — [Casiez](https://gery.casiez.net/1euro/)
- Engine-provided Two Bone IK with a Hint covers limb IK with linear weights for blending. — [Unity Animation Rigging](https://docs.unity3d.com/Packages/com.unity.animation.rigging@1.3/manual/constraints/TwoBoneIKConstraint.html)
- Closed-form IK plus blending at plant boundaries is the classic footskate fix. — [Kovar et al. 2002](https://research.cs.wisc.edu/graphics/Gallery/kovar.vol/Cleanup)
- Simple limb lengthening was perceptually preferred over complex fixes. — [SCA 2011 perceptual study](https://unpaywall.org/10.2312%2FSCA%2FSCA11%2F287-294)
- Unity Humanoid muscle-space retargeting transfers one clip across humanoid avatars; Translate DoF should stay off unless needed, for cost. — [Unity muscle definitions](https://docs.unity.com/en-us/engine/current/manual/animation-section/animation-mecanim/avatar-creationand-setup/muscle-definitions)
- Spline fill is appropriate for short gaps with good data on both sides. — [Vicon Nexus](https://help.vicon.com/space/Nexus215/11381392.md)

### Inferences
- Order matters:
  1. Filter positions first.
  2. Then enforce bone lengths.
  3. Then solve rotations.
  4. Then retarget.
  5. Then detect contacts and lock feet on the target rig. Proportions change foot trajectories, so contacts should be detected on the target, or detected on the source and mapped to the target.
- Skip FBBIK, FABRIK and DLS unless you are reconstructing a body from sparse effectors (e.g. head plus hands). With full-body tracked positions they add cost and tuning without a quality gain.
- Use the t3ssel8r-style second-order system only at runtime, for secondary or procedural layers (look-at, IK target follow), with the k2 clamp for variable dt.

### Gaps
- No source quantified the end-to-end quality gain from each step. The ranking above is a judgement based on the cited methods' properties, not on measured comparisons.
