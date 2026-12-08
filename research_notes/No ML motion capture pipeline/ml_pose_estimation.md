# Offline On-Device ML Human Pose Estimation for Monocular Video to 3D Game Motion (C++, Apple Silicon, portable)

Research date: 2026-12-08. Scope: 2D keypoints, 3D lifting, mesh/rotation recovery, world trajectory, C++ deployment, failure modes, hybrids, and licensing for a commercial mobile game. Claims tagged "(not verified this session)" come from background knowledge and need checking before the report relies on them.

## 1. 2D whole-body keypoint models: accuracy, speed, keypoint sets, licenses

### Takeaway
RTMPose/RTMW from MMPose is the best mix of accuracy, speed and deployability. It runs in C++ via ONNX, ships 17/26/133-keypoint variants, and gets 75.8 AP COCO for the m model and about 70 AP COCO-WholeBody for RTMW-l/x. MediaPipe BlazePose is lighter (33 landmarks plus metric "world" landmarks) but less accurate, and its current Tasks API lacks a documented C++ path. Sapiens v1 (CC BY-NC 4.0) blocks commercial use. Sapiens2 (April 2026, 308 keypoints) uses a custom license that is unverified.

### Cited Findings
- RTMPose COCO body AP (17 kp): t/s/m/l/l-384 = 68.5/72.2/75.8/76.5/78.3. Body8-trained RTMPose-x reaches 78.8 AP — [MMPose RTMPose project](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose)
- COCO-WholeBody (133 kp): RTMPose-m 58.2, RTMPose-x (384x288) 65.3, RTMW-l (384x288) 70.1, RTMW-x (384x288) 70.2. These are Cocktail14-trained. A DWPose-style COCO+UBody RTMPose-l at 384x288 reaches 66.5 — [MMPose RTMPose project](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose)
- Keypoint sets offered: 17 (COCO), 26 (Halpe26, which adds feet: heel/big toe/small toe), 133 (WholeBody: body, feet, face, hands), 21 (hand), 106 (face) — [MMPose RTMPose project](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose)
- Speed: RTMPose-m 90+ FPS on an Intel i7-11700 CPU and 430+ FPS on a GTX 1660 Ti. RTMPose-s 70+ FPS on a Snapdragon 865 — [RTMPose paper](https://arxiv.org/pdf/2303.07399.pdf); [MMPose project](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose)
- RTMPose-m through ONNX Runtime CPU at 256x192: 11.06 ms mean latency (90.4 FPS) — [MMPose deploy guide](https://mmpose.readthedocs.io/en/latest/user_guides/how_to_deploy.html)
- MMPose notes that combined-dataset Model Zoo results "are not suitable for academic comparison" — [MMPose RTMPose project](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose)
- MediaPipe Pose Landmarker: lite/full/heavy bundles (detector 224x224, landmarker 256x256, float16), a BlazePose variant on a MobileNetV2-like CNN, "optimized for on-device, real-time fitness applications". It outputs 33 landmarks as normalized image coordinates plus world landmarks in meters with the hip-midpoint origin, with visibility/presence scores and an optional segmentation mask. Listed platforms are Web, Android, iOS, Python and Flutter. C++ is not listed — [Google MediaPipe Pose Landmarker docs](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker)
- Sapiens (v1, ECCV 2024): 0.3B/0.6B/1B/2B models, native 1024x1024, with a "Sapiens-Lite" 4x-faster inference path. The license is CC BY-NC 4.0, which allows "NonCommercial purposes only". **Blocks commercial use** — [Sapiens repo](https://github.com/facebookresearch/sapiens); [Sapiens LICENSE](https://raw.githubusercontent.com/facebookresearch/sapiens/main/LICENSE)
- Sapiens2: released April 24, 2026, with 308 whole-body keypoints and sizes 0.1B/0.4B/0.8B/1B/5B (plus a 1B 4K variant). Trained mostly at 1024x768, under a custom "Sapiens2 License" — [Sapiens2 repo](https://github.com/facebookresearch/sapiens2)
- DWPose-style (RTMW-x + YOLOX-m) ONNX packages run under onnxruntime with the CoreML EP on Apple Silicon and CUDA elsewhere — [SceneWorks dwpose-onnx (HF)](https://huggingface.co/SceneWorks/dwpose-onnx)

### Inferences
- For a game skeleton, feet matter for contact and toe roll. RTMPose Halpe26 or RTMW-133 give heel and toe points that COCO-17 lacks. MediaPipe 33 also has heel and foot-index points.
- MediaPipe's 0-1 normalized landmarks plus hip-relative metric world landmarks make it a quick baseline. Its world z is a per-frame estimate with no temporal model, so expect jitter. Its accuracy is below RTMPose-l/RTMW for unusual poses (the docs pitch it at fitness use).
- Sapiens2's 308 keypoints and high resolution would be attractive for accuracy, but 0.4B+ ViTs at 1024x768 are slow on a laptop. Its license must be read before any use.

### Gaps
- Code and weight licenses for MMPose/RTMPose/RTMW/RTMO, ViTPose, DWPose and MediaPipe were not verified this session. From background knowledge (not verified this session): MMPose code is Apache-2.0, ViTPose code is Apache-2.0, DWPose code is Apache-2.0, and MediaPipe is Apache-2.0. **Key open issue:** the training data (COCO images under mixed Flickr licenses, plus Cocktail14 and UBody, some of which are research-only) may encumber weights. Pretrained weights' commercial status is legally unsettled and should go to counsel.
- RTMO (one-stage multi-person) metrics were not captured. From background knowledge (not verified this session), RTMO-l gets about 74.8 COCO AP.
- ViTPose numbers were not captured. From background knowledge (not verified this session), ViTPose-H gets about 79-80 COCO AP, and ViTPose-G about 81.1 with extra data.
- No published RTMPose fps on Apple Silicon M-series with the CoreML EP was found. It must be benchmarked locally.
- The Sapiens2 LICENSE.md text was not read.

## 2. 3D lifting from 2D sequences (VideoPose3D, MotionBERT, MotionAGFormer, PoseFormerV2)

### Takeaway
Temporal lifters reach about 37-45 mm MPJPE on Human3.6M with 243-frame windows. MotionBERT (Apache-2.0 code) and MotionAGFormer (38.4 mm) lead. They output only 17 H36M joint positions, with no rotations, hands or feet. They are trained on Human3.6M, whose dataset license is research-only, so even permissively licensed code can carry weight-license risk.

### Cited Findings
- MotionBERT: H36M MPJPE 39.2 mm from scratch and 37.2 mm fine-tuned. Input is H36M-format 17 keypoints, with variable length up to 243 frames. Code is Apache-2.0. A mesh-recovery variant gets 88.1 mm MPVE on 3DPW. Model sizes are 162 MB (full) and 61 MB (Lite) — [MotionBERT repo](https://github.com/Walter0807/MotionBERT)
- MotionAGFormer (WACV 2024): B and L variants both 38.4 mm P1 at 243 frames. The S variant (81 frames, 4.8M params) gets 42.5 mm, and XS (27 frames, 2.2M params) gets 45.1 mm — [MotionAGFormer paper](https://arxiv.org/pdf/2310.16288); [code](https://github.com/taatiteam/motionagformer)
- PoseFormerV2 (CVPR 2023): 45.2 mm P1 at 243 frames, 14.3M params, as reported in MotionAGFormer's table — [MotionAGFormer paper](https://ar5iv.labs.arxiv.org/html/2310.16288); [PoseFormerV2 paper](https://openaccess.thecvf.com/content/CVPR2023/papers/Zhao_PoseFormerV2_Exploring_Frequency_Domain_for_Efficient_and_Robust_3D_Human_CVPR_2023_paper.pdf)
- Human3.6M is not freely downloadable and is gated by request to the official site — [MotionAGFormer paper/repo notes](https://ar5iv.labs.arxiv.org/html/2310.16288)

### Inferences
- Lifters are small (2-60M params) and simple to export to ONNX, so they suit C++ deployment. Joint positions still need IK to produce rotations for a game rig, and roll/twist about bones (e.g. forearm) is unobservable from 17 points.
- H36M MPJPE comes from a lab setting with 4 cameras and limited poses. In-the-wild error is much higher. This benchmark is a weak proxy for game-mocap quality on throws, crouches and jumps.

### Gaps
- VideoPose3D license and MPJPE were not fetched. From background knowledge (not verified this session), it is CC BY-NC 4.0 (**blocks commercial use**) with about 46.8 mm MPJPE at 243 frames on CPN-detected 2D.
- Licenses for MotionAGFormer and PoseFormerV2 were not confirmed.
- The exact Human3.6M license text was not fetched. Background knowledge says it is academic/non-commercial use only (not verified this session).

## 3. Mesh/rotation recovery giving joint rotations (HMR 2.0, WHAM, TRAM, GVHMR, CameraHMR, SMPLer-X, SAM 3D Body) and the SMPL licensing problem

### Takeaway
Most state-of-the-art HMR methods output SMPL/SMPL-X, whose model license prohibits commercial use, including "production of other artifacts for commercial purposes". A commercial license is sold via Meshcapade. GVHMR's own code is also non-commercial. The big 2025-2026 change is **Meta's SAM 3D Body (Nov 2025) on the Momentum Human Rig (MHR, Apache-2.0)**, under the SAM License that permits commercial use. It is the most license-viable route to per-joint rotations without SMPL, though it is a large single-image ViT-H/DINOv3 model.

### Cited Findings
- The SMPL-X license is limited to "non-commercial scientific research, non-commercial education, or non-commercial artistic projects". It prohibits "incorporation in a commercial product", "use in a commercial service", "production of other artifacts for commercial purposes", and training models for commercial purposes. It bans redistribution and reverse engineering and is governed by German law. The model "is also available for commercial licensing through Meshcapade.com" (contact smpl@max-planck-innovation.de) — [SMPL-X model license](https://smpl-x.is.tue.mpg.de/modellicense.html)
- Meshcapade sells SMPL in Micro/SME/Enterprise tiers with separate R&D and Commercial prices per year. R&D excludes product development, customer-facing use and redistribution, so shipping needs the Commercial tier. The Avatar Tech add-on is €2,000/yr (Micro) and €10,000/yr (SME) commercial — [Meshcapade body models](https://meshcapade.com/assets/body-models); [Meshcapade Avatar Tech](https://meshcapade.com/assets/avatar-tech); [Meshcapade SMPL license FAQ](https://meshcapade.notion.site/The-SMPL-Model-Licenses-2144560e54388085af5eff111fcdf266)
- **Unconfirmed conflicting claim:** an aggregator says Epic Games acquired Meshcapade on 2026-02-18 and the platform closed in April 2026. This is single-source and must be verified — [aipicks.jp](https://aipicks.jp/tool/meshcapade); contradicted (implicitly) by Meshcapade's still-live pricing pages [Meshcapade](https://meshcapade.com/assets/body-models)
- WHAM (CVPR 2024): code is MIT. It uses ViTPose for 2D and DPVO/DROID-SLAM for camera, and requires SMPL registration. SLAM can be skipped for camera-frame-only motion. Evaluation covers 3DPW, RICH and EMDB, including W-MPJPE/WA-MPJPE — [WHAM repo](https://github.com/yohanshin/WHAM)
- GVHMR (SIGGRAPH Asia 2024, TPAMI 2026): world-grounded via gravity-view coordinates. Use `-s` for a static camera. In March 2025 it replaced DPVO with "SimpleVO" — [GVHMR repo](https://github.com/zju3dv/GVHMR). Its license is a custom ZJU license "for educational, research and non-profit purposes only", and modifications are "prohibited for commercial use". Commercial licensing is via xwzhou@zju.edu.cn. **Blocks commercial use** — [GVHMR LICENSE](https://raw.githubusercontent.com/zju3dv/GVHMR/main/LICENSE)
- SAM 3D Body (Meta; checkpoints released 2025-11-19; arXiv 2602.15989): estimates body, feet and hand pose on MHR, with 2D keypoints/masks usable as prompts. Backbones are DINOv3-H+ (840M) and ViT-H (631M). Single-image. MPJPE is 54.8 on 3DPW (both backbones) and 61.7/62.9 on EMDB. PVE on RICH is 60.3/61.7 — [SAM 3D Body repo](https://github.com/facebookresearch/sam-3d-body)
- The SAM License grants a "non-exclusive, worldwide, non-transferable and royalty-free limited license" to use, reproduce, distribute and modify. It has no non-commercial restriction. Redistribution must include a copy of the agreement. Exclusions cover trade controls/ITAR, military, nuclear, espionage and weapons uses. It prohibits reverse engineering and terminates on IP litigation. Meta may modify the terms — [SAM 3D Body LICENSE](https://raw.githubusercontent.com/facebookresearch/sam-3d-body/main/LICENSE)
- MHR (Momentum Human Rig) is Apache-2.0. It is a parametric skeleton, skinned mesh, body blendshapes/pose correctives and facial blendshapes, "friendly for both CG and CV communities" — [MHR repo](https://github.com/facebookresearch/MHR); Meta calls it a "permissive commercial license" — [Meta SAM 3D blog](https://ai.meta.com/blog/sam-3d/)
- FAB ("Fast and Accurate Body Estimation in Pixels, World Space and Scenes", arXiv 2611.25801, submitted 2026-11-19) distills a ViT-L student from SAM 3D Body. It predicts joints, surface points and an MHR head (then fits SMPL), runs real-time single-person on an RTX 4070 Ti SUPER, and is 4.6x faster than SAM 3D Body eager PyTorch. It estimates world-space motion and heel/toe/hand/knee contacts. Code and license are not stated — [arXiv 2611.25801](https://arxiv.org/abs/2611.25801)

### Inferences
- For a commercial game with rotations, there are three viable routes:
  - (a) SAM 3D Body/MHR outputs retargeted to the game rig, with temporal smoothing added since it is per-frame.
  - (b) A permissive 2D model plus lifter plus custom IK on your own skeleton, which avoids SMPL entirely.
  - (c) An SMPL-based method (WHAM's code is MIT) with a paid Meshcapade commercial SMPL license, plus checking each method's weights and training-data license.
- WHAM's MIT code does not cure the SMPL dependency. Its regressor outputs SMPL pose parameters, so the SMPL license applies to use of the model and outputs.
- FAB is the closest thing to "fast, world-space, contacts, MHR" but is research-fresh with unknown license. Track it.

### Gaps
- Not verified this session: licenses and numbers for HMR 2.0/4DHumans (code believed MIT, SMPL-dependent), TRAM, CameraHMR, SMPLer-X (believed S-Lab non-commercial), PromptHMR, and Multi-HMR (custom non-commercial NAVER license per HF space listing).
- Whether MPI's SMPL license treats generated animation data (not the mesh) as "artifacts" was not clarified by a lawyer or FAQ.
- No ONNX export or C++ path for SAM 3D Body was found. Feasibility of exporting a 631-840M ViT to CoreML is untested.
- Sapiens2 and MHR in-game retargeting tooling was not investigated.

## 4. World-space trajectory and foot contact

### Takeaway
WHAM, GVHMR and TRAM recover a global root trajectory. They use SLAM/visual odometry for a moving camera, which can be skipped for a static one. On EMDB-2, TRAM beats GVHMR in one 2026 comparison (WA-MPJPE 76.4 vs 111.0 mm, RTE 1.4% vs 2.0%). Newer 2026 work (GravHMR, DuoMo, FAB) improves further and adds explicit contacts. For a game, a tripod-static phone shot sidesteps the hardest part (camera-motion scale).

### Cited Findings
- On EMDB-2, GVHMR gets WA-MPJPE 111.0, W-MPJPE 276.5 and RTE 2.0%. TRAM gets 76.4, 222.4 and 1.4% — [MoVelo paper table](https://arxiv.org/pdf/2611.37331)
- GravHMR reports 57.4 / 154.0 mm WA-/W-MPJPE100 on EMDB-2, and only GENMO has lower RTE (1.0%) — [GravHMR](https://arxiv.org/pdf/2611.29614)
- DuoMo reports W-MPJPE 16% lower on EMDB and 30% lower on RICH than the next best, and uses TRAM's camera motion. Cross-paper numbers depend on camera-pose source — [DuoMo](https://arxiv.org/pdf/2603.03265)
- WHAM uses SLAM (DPVO/DROID-SLAM) for camera. Its default focal assumption follows CLIFF unless intrinsics are supplied — [WHAM repo](https://github.com/yohanshin/WHAM)
- GVHMR: static-camera mode skips VO, and SimpleVO replaced DPVO in March 2025 — [GVHMR repo](https://github.com/zju3dv/GVHMR)
- FAB predicts heel/toe/hand/knee contacts and aligns the body to fused static-scene depth — [arXiv 2611.25801](https://arxiv.org/abs/2611.25801)
- TRAM addresses global trajectory from in-the-wild video — [TRAM paper](https://arxiv.org/pdf/2403.17346); camera-scale calibration from humans — [Humans as Checkerboards](https://arxiv.org/pdf/2407.00574)

### Inferences
- With a static camera, a simple trajectory is possible. Integrate root velocity from a lifter/HMR and pin feet when the predicted or heuristic contact is on. The heuristic is foot height plus velocity below threshold. This is classical and license-free.
- DPVO/DROID-SLAM are CUDA-heavy PyTorch, so a moving-camera pipeline is the hardest part to port to C++/CoreML. Recommend capturing with a static phone.

### Gaps
- WHAM's foot-contact head was not confirmed in this session's README fetch. Background knowledge: WHAM predicts foot-ground contact probabilities and uses them to refine trajectory (not verified this session).
- Licenses for TRAM, GravHMR and DuoMo were not checked.

## 5. Deployment in C++ (ONNX Runtime EPs, OpenCV DNN, MediaPipe C++, ncnn, TensorRT)

### Takeaway
ONNX Runtime is the portable backbone. Use the CoreML EP on macOS (MLProgram format, static shapes, model cache), DirectML/CUDA/TensorRT on Windows, and CUDA/CPU on Linux. The RTMPose family already has ONNX exports, the rtmlib reference pipeline, and MMDeploy C++ SDK binaries. MediaPipe's legacy solutions have been unsupported since March 2023, and its Tasks docs list no C++ target, which makes it the weakest choice for a portable C++ app.

### Cited Findings
- ONNX Runtime CoreML EP needs macOS 10.15+. NeuralNetwork is the default format. MLProgram needs macOS 12+. Options:
  - MLComputeUnits (CPUOnly / CPUAndNeuralEngine / CPUAndGPU / ALL)
  - ModelFormat
  - RequireStaticInputShapes (dynamic shapes may hurt performance)
  - EnableOnSubgraphs
  - ModelCacheDirectory (ORT does not delete stale cache entries)
  - ProfileComputePlan
  - AllowLowPrecisionAccumulationOnGPU

  — [ORT CoreML EP docs](https://onnxruntime.ai/docs/execution-providers/CoreML-ExecutionProvider.html)
- CoreML op limits: Conv/pool are 1D/2D only. Conv weights, Gemm/MatMul B and Slice params must be constant. Pow is fp32 only. Resize is heavily constrained. CoreML takes only the nodes it supports, and ANE use is not guaranteed — [ORT CoreML EP docs](https://onnxruntime.ai/docs/execution-providers/CoreML-ExecutionProvider.html)
- C++ registration: `SessionOptions.AppendExecutionProvider("CoreML", options)`. CoreML is not enabled by default. The old flag API is deprecated since ORT 1.20 — [ORT CoreML EP docs](https://onnxruntime.ai/docs/execution-providers/CoreML-ExecutionProvider.html)
- rtmlib runs RTMPose without PyTorch/MMCV on OpenCV, ONNXRuntime or OpenVINO backends and auto-downloads ONNX. MMDeploy C++ SDK has prebuilt `det_pose`/`pose_tracker` binaries for Linux/Windows with ORT/TensorRT backends and is "6-10 times faster" than demo scripts. MMDeploy also exports ncnn and OpenVINO — [MMPose RTMPose project](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose); [rtmlib](https://github.com/Tau-J/rtmlib); a CoreML fork exists — [rtmlib-coreml](https://github.com/Kinetix-ML/rtmlib-coreml)
- MediaPipe legacy solutions are unsupported since 2023-03-01 (code/binaries remain as-is). Pose moved to the Tasks API — [MediaPipe Solutions guide](https://developers.google.com/edge/mediapipe/solutions/guide). The Pose Landmarker platform list does not include C++ — [Pose Landmarker docs](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker)
- CoreML through ORT on M1 for YOLOv11n: 7-8 ms median, and needs warmup — [nativeORT benchmark](https://cran.r-project.org/web/packages/nativeORT/vignettes/BenchmarkPerformance.html)
- The MotionBERT checkpoint is 162 MB (Lite 61 MB) — [MotionBERT](https://github.com/Walter0807/MotionBERT). SAM 3D Body has 631M/840M params — [SAM 3D Body](https://github.com/facebookresearch/sam-3d-body)

### Inferences
- Recommended C++ stack:
  - FFmpeg/AVFoundation decode.
  - ONNX Runtime (one API across OSes) with a person detector (YOLOX/RTMDet ONNX) and RTMPose/RTMW top-down on 256x192 or 384x288 crops.
  - A lifter or HMR model as a second ONNX session.
  - Your own C++ for smoothing, IK and retargeting.

  Pose models run on crops, so 1080p input mostly costs decode and resize. Batch processing far faster than real time is plausible on an M4 Pro for RTMPose-class models.
- Export tips:
  - Fix input shapes, e.g. batch=1 and a fixed T for temporal lifters with sliding windows.
  - Prefer MLProgram.
  - Set ModelCacheDirectory and version the key.
  - Use ProfileComputePlan to catch CPU fallbacks. Transformer lifters may hit unsupported ops and partly fall back to CPU, which is acceptable for batch use.
- OpenCV DNN can load simple ONNX CNNs (RTMPose's SimCC head is plain), but op coverage for transformers is weaker. Use it as a fallback, not the primary.

### Gaps
- No published Apple Silicon (M4 Pro) fps for RTMPose/RTMW/MotionBERT/SAM 3D Body under CoreML was found. Local benchmarking is required.
- Specifics of DirectML/TensorRT EPs, OpenCV DNN supported layers, and ncnn Apple Metal (Vulkan via MoltenVK) were not fetched this session.
- MediaPipe C++ Tasks API availability via Bazel (it exists in-repo under `mediapipe/tasks/cc`, per background knowledge) is not officially documented as a supported platform. Not verified this session.

## 6. Known failure modes and mitigations

### Takeaway
Monocular pipelines degrade on occlusion, self-occlusion, motion blur, rare poses and depth ambiguity. Per-frame models jitter. Temporal models (243-frame lifters, WHAM/GVHMR-style RNN/transformers) and confidence-weighted filtering are the standard mitigations. Benchmarks under-represent throwing, crouching and jumping.

### Cited Findings
- Temporal lifters use up to 243 frames of context. Shorter windows (27-81) lose accuracy (MotionAGFormer XS 45.1 mm vs B 38.4 mm) — [MotionAGFormer](https://arxiv.org/pdf/2310.16288)
- MediaPipe exposes per-landmark visibility and presence scores, usable for confidence weighting — [Pose Landmarker docs](https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker)
- SAM 3D Body accepts 2D keypoint or mask prompts to steer hard cases — [SAM 3D Body](https://github.com/facebookresearch/sam-3d-body)
- World-space metrics depend heavily on camera-pose accuracy — [DuoMo](https://arxiv.org/pdf/2603.03265)

### Inferences
- Mitigations:
  - Shoot at a high frame rate (60-240 fps phone slow-mo) with fast shutter and good light to cut blur on throws.
  - Wear fitted clothing.
  - Frame the full body with a static camera.
  - Use per-joint confidence to gate a One-Euro/Kalman filter or to drop and interpolate low-confidence frames before lifting.
  - Enforce constant bone lengths (from the first N confident frames) and joint limits during IK.
  - Use foot-contact locking to remove skating.
- Hands holding a thrown object and the release moment are where 2D whole-body hand keypoints (RTMW) and high fps matter most.

### Gaps
- No quantitative study of these failure modes (e.g. error on throws or crouches) was found this session.

## 7. Hybrid: ML 2D keypoints plus classical refinement (optical flow, bone-length constraints, multi-view triangulation)

### Takeaway
A hybrid is the most license-safe and controllable design. Use permissive 2D keypoints and add classical geometry: triangulation from 2+ synchronized, calibrated phones (removes monocular depth ambiguity), bone-length/joint-limit IK, contact locking and temporal smoothing. Single-view learned lifting or HMR remains the fallback for one camera.

### Cited Findings
- rtmlib/MMDeploy provide a `pose_tracker` and detector+pose C++ pipelines that are suitable as the 2D front end — [MMPose RTMPose project](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose)
- RTMPose-family whole-body ONNX models are already packaged for CoreML/CUDA use — [SceneWorks dwpose-onnx](https://huggingface.co/SceneWorks/dwpose-onnx)

### Inferences
- With 2 phones: calibrate (checkerboard/ChArUco via OpenCV), sync (audio clap or flash), run 2D per view, then use DLT plus confidence-weighted bundle adjustment. Pose2Sim is the known open-source reference for this RTMPose-based multi-view approach (not verified this session). This gives metric 3D without H36M/SMPL-trained weights.
- Optical flow (OpenCV DIS/Farneback) can refine keypoints across frames or fill short occlusions, but adds complexity. Temporal filtering usually captures most of the gain.
- Recommended pipeline for a commercial game (synthesis):
  1. RTMPose/RTMW (or Halpe26) ONNX via ORT on CoreML, or MediaPipe if simplicity wins.
  2. Confidence filtering plus smoothing.
  3. One of two 3D paths: (a) multi-view triangulation if 2+ phones, or (b) a monocular lifter (MotionBERT-Lite, Apache code, but H36M-trained weights carry risk) or SAM 3D Body/MHR (SAM License, commercial-OK) for rotations.
  4. Custom IK/retarget to the game skeleton with bone-length constraints and foot contacts.
  5. Avoid GVHMR, Sapiens v1, VideoPose3D and any SMPL-output method unless a commercial license is bought.

### Gaps
- No accuracy comparison of 2-view triangulation vs monocular HMR on phone footage was found this session.
- Pose2Sim license and details were not fetched.
