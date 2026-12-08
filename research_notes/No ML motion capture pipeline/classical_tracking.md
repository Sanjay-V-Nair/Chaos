# Classical (non-ML) Human Motion Capture from Video

Scope: purely algorithmic methods (no neural nets, no trained models, no learned priors) for getting 2D/3D human skeletal motion from video, for a standalone C++ video-to-animation tool used by a solo or small studio with phones and a laptop. OpenPose / MediaPipe and similar learned pose estimators are excluded and appear only as the comparison point.

Research note: several primary PDFs (Deutscher 2001, Balan 2005, HumanEva IJCV 2010, Taylor CVIU 2000) were downloaded but could not be text-extracted in this environment (no pdftotext/poppler), so some numbers below come from abstracts, search excerpts or secondary citations. Where that is the case, it is flagged.

## 1. Marker-based capture with ordinary cameras (colored markers, retroreflective markers, fiducials) and how commercial optical mocap labels, gap-fills and solves

### Takeaway
Marker-based capture is the only classical route with well-documented, robust accuracy. Commercial systems use roughly 37-57 markers on a full body. Labelling comes from a skeleton template (a kinematic model of where markers sit), not from marker appearance. Short occlusions are filled by interpolation, or by rigid-body relationships with neighbouring markers on the same segment. Fiducial markers (ArUco/AprilTag) carry an ID, which removes the labelling problem, but they need a flat, visible face and enough pixels per tag, which bodies in motion often do not give.

### Cited Findings
- **Marker counts in commercial sets.** OptiTrack's current full-body sets are Baseline (41), Core (50), Biomech (57) and Conventional (39). An older v2.3 doc lists a Baseline (37) set. — [OptiTrack Baseline 41](https://docs.optitrack.com/markersets/full-body/baseline-41); [OptiTrack Biomech 57](https://docs.optitrack.com/v3.0/markersets/full-body/biomech-57); [OptiTrack Baseline 37 (v2.3)](https://docs.optitrack.com/v2.3/markersets/full-body/baseline-37)
- **Vicon Plug-in Gait.** The full-body Plug-in Gait model uses 39 markers on anatomical landmarks (e.g. a left-front-head marker at the left temple). — [JSSM table of 39-marker Plug-In Gait landmarks](https://www.jssm.org/tablejssm-15-92.xml/table002.xml); [Vicon Plug-in Gait Reference Guide](https://help.vicon.com/download/attachments/11378719/Plug-in%20Gait%20Reference%20Guide.pdf)
- **Vicon labelling.**
  - Labelling is driven by a template (.vst, e.g. "PlugInGait FullBody Ai.vst"), which holds the marker set and the generic relationships between markers. [Vicon Nexus help](https://help.vicon.com/space/Nexus215/11378233.md)
  - Vicon's native skeleton templates label using a kinematic skeleton rather than inter-marker distances, so one dropped marker does not break labelling for the rest of the chain. [Vicon Nexus native skeleton templates](https://info.vicon.com/hubfs/software/nexus-native-skeleton-templates.pdf)
- **Vicon gap filling.** Nexus offers two modes:
  - Rigid-body fill uses the relationship among selected markers.
  - Kinematic fill uses marker-to-segment links from the labelling template and needs a Kinematic Fit pipeline step.

  — [Vicon Nexus native skeleton templates](https://info.vicon.com/hubfs/software/nexus-native-skeleton-templates.pdf)
- **Typical research practice.** Spline interpolation for gaps under 20 frames, plus rigid-body fill on the foot, ankle, hip and sacral markers. This is one study's protocol, not a Vicon default. — [BioMedical Engineering OnLine 2023](https://doi.org/10.1186/s12938-023-01177-w)
- **Extra markers help.** Adding markers beyond the standard set gives a source for rigid-body or pattern fills when a required marker is hidden for several frames. — [PMC3813748](https://pmc.ncbi.nlm.nih.gov/articles/PMC3813748)
- **OptiTrack Motive labelling.**
  - The auto-labeler uses rigid-body and skeleton asset definitions to label reconstructed 3D trajectories that resemble the asset's marker arrangement. It runs in real time in Live mode and can be re-run in post. [OptiTrack Labeling (v3.0)](https://docs.optitrack.com/v3.0/motive/labeling)
  - The docs advise labelling the hip segment first; manually assigning hip markers sometimes lets the auto-labeler label the whole asset. [OptiTrack Labeling](https://docs.optitrack.com/motive/labeling)
- **OptiTrack occlusion handling.**
  - For skeletons, asset definitions are used to place a virtual reconstruction where an occluded marker is expected. [OptiTrack Skeleton Tracking (v3.0)](https://docs.optitrack.com/v3.0/motive/skeleton-tracking)
  - The live-reconstruction "maximum gap frames" setting is how many frames a marker may be hidden before it is truncated or unlabelled. [OptiTrack v2.0 Live Reconstruction settings](https://v20.wiki.optitrack.com/index.php?title=Application_Settings:_Live_Reconstruction)
- **OptiTrack gap fill.** The Fill Gaps tool interpolates (for example linear, a first-degree approximation). When several markers are selected, a rigid-body relationship among them fills the target marker's gap. — [OptiTrack Data Editing (v3.0)](https://docs.optitrack.com/v3.0/motive/data-editing)
- **OptiTrack's own caveat.** Joint angles exported from Motive are meant for basic visualization; rigorous analysis should send the 3D marker data to biomechanics software. — [OptiTrack biomechanics markersets](https://docs.optitrack.com/movement-sciences/movement-sciences-markersets/biomechanics-markersets)
- **Fiducial corner precision.** In one benchmark, the default ArUco detector had the lowest average corner error, 0.140 px, versus 0.225 px for AprilTag. — [Romero-Ramirez et al., Speeded Up Detection of Squared Fiducial Markers](http://andrewd.ces.clemson.edu/courses/cpsc482/papers/RMM18_speededAruco.pdf)
- **AprilTag edge refinement.** One paper reports a median corner error of 0.017 px, versus 0.17 px for OpenCV's standard corner refinement. — [Determining and Improving the Localization Accuracy of AprilTag Detection](https://www.researchgate.net/publication/344982809_Determining_and_Improving_the_Localization_Accuracy_of_AprilTag_Detection)
- **Fiducial pose error depends on viewing angle and the test setup.**
  - TopoTag reports AprilTag beats ArUco at small marker angles (30° or less) but does worse at larger angles. Its tables show ArUco position errors of about 8-10 mm and AprilTag about 2.7-3.2 mm.
  - A different benchmark (DeepTag) shows about 0.6-0.8 mm for both, so the numbers are not comparable across papers.

  — [TopoTag (arXiv 1908.01450)](https://arxiv.org/pdf/1908.01450); [DeepTag (arXiv 2105.13731)](https://arxiv.org/pdf/2105.13731v1)

### Inferences
- **Recommended route.** For a phone-based tool, small high-contrast markers (colored stickers or retroreflective tape lit by the phone flash) plus multi-view triangulation reproduce the commercial pipeline: detect blobs, triangulate 3D points, label with a skeleton template, fill gaps, then solve the skeleton. That pipeline is fully algorithmic.
- **How the stages map to classical methods.**
  - Detection: color thresholding or blob detection.
  - Labelling: nearest-neighbour tracking in 3D plus a skeleton template.
  - Gap fill: spline or rigid-body fill.
  - Solve: inverse kinematics / least squares on joint angles.
- **Why fiducials help, and where they fail.** Tag IDs remove the hardest step (labelling and identity swaps). However, 2.7-10 mm error per tag on a bench rises sharply when tags are small, blurred, or seen at oblique angles on curved limbs. Fiducials therefore suit rigid parts (head band, pelvis belt, back plate) better than every joint. A hybrid works well: a few large tags on the pelvis, chest and head to anchor identity and orientation, plus color dots on the limbs.
- **Marker budget.** Roughly 39-41 markers is the commercial full-body norm. Game animation (not biomechanics) needs only enough markers to define each segment's orientation (at least 3 non-collinear points per rigid segment, or 2 plus a joint constraint). Commercial sets suggest about 35-40 markers. A minimal joint-centre set (about 15-20 markers) would give positions but weak axial rotation (forearm twist, head yaw).

### Gaps
- I could not retrieve Vicon's own gap-length defaults or Vicon/OptiTrack accuracy figures with consumer cameras. The vendor numbers apply to dedicated IR strobe cameras, not phones.
- I found no published accuracy figures for colored-sticker tracking with phones specifically.
- No source quantified labelling-error rates of template-based auto-labelling.

## 2. Markerless classical methods: background subtraction and silhouettes, analysis-by-synthesis model fitting, annealed particle filters, pictorial structures, optical flow

### Takeaway
The best-documented pre-deep-learning markerless tracker is the annealed particle filter (APF) fitted to silhouettes and edges. It reaches about 40-60 mm mean joint error with 3-4 calibrated, synchronized cameras in a controlled studio with a clean background. With 2 cameras or 1 camera it loses track within about 1 second. Monocular classical markerless tracking of a full body is not reliable enough for a production tool without heavy manual correction.

### Cited Findings
- **APF origin.** Deutscher, Blake and Reid introduced the annealed particle filter (CVPR 2000; IJCV 2005) for full articulated body motion, targeting search spaces of about 30 or more dimensions. — [Deutscher et al. IJCV 2005 (DOI)](https://www.doi.org/10.1023/B:VISI.0000043757.18370.9C); [Deutscher et al. CVPR 2001](https://www.doc.ic.ac.uk/~ajd/Publications/deutscher_etal_cvpr2001.pdf); [Adelaide-hosted 2001 paper "Markerless Motion Capture of Complex Full Body Movement for Character Animation"](https://media.adelaide.edu.au/acvt/Publications/2001/2001-Markerless%20Motion%20Capture%20of%20Complex%20Full-Body%20Movement%20for%20Character%20Animation.pdf)
- **Partitioned APF.** A follow-up applied a partitioned APF to a 34-DOF human model and reported about a 4x speed-up over the original APF. — [BMVC 2008 paper 261](https://bmva-archive.org.uk/bmvc/2008/papers/261.pdf)
- **APF theory.** Gall, Rosenhahn and Seidel (JMIV 2007) analysed APF theory and parameter choices, noting that the original papers showed strong experimental results without deeper mathematical analysis. — [Gall et al. JMIV 2007](https://ipa.iwr.uni-heidelberg.de/ipabib_old/Papers/Particle-JMIV07.pdf)
- **Balan, Sigal and Black (2005), quantitative evaluation.** Both the standard and annealed particle filters worked in practice. APF was more accurate but "has a significant failure mode when dealing with ambiguous data", and the practical difference was slight. — [Balan et al. 2005](https://www.cs.ubc.ca/~lsigal/Publications/balan05evaluation.pdf)
- **Balan et al. accuracy figures.**
  - Excerpted figures from the paper: tracking error of 41±2.4 mm with constraints and 63±16 mm without. (From a search excerpt; the full table could not be read.) [Balan et al. 2005](https://www.cs.ubc.ca/~lsigal/Publications/balan05evaluation.pdf)
  - Secondary account (Darby thesis): an average lower bound of 41 mm absolute joint error for a walking subject with 1000 particles and 3 cameras, and tracking failure in the 2-camera and monocular cases after about 1 second. [Darby, Li and Costen / Darby thesis (BMVA 2010)](https://bmva-archive.org.uk/theses/2010/2010-darby.pdf)
- **HumanEva baseline.** HumanEva (Sigal, Balan, Black, IJCV 2010) has a baseline 3D tracker using SIR and annealed particle filtering, and notes that four camera views were needed for stable tracking. The error metric is mean 3D distance between virtual marker / joint locations, in mm. — [HumanEva IJCV 2010](https://link.springer.com/article/10.1007/s11263-009-0273-6); [HumanEva PDF](https://files.is.tue.mpg.de/black/papers/ehumIJCV10web.pdf)
- **Surveys.** Moeslund, Hilton and Krüger (CVIU 104:90-126, 2006) surveyed more than 350 publications from 2000-2006 on initialization, tracking, pose estimation and recognition. It is the sequel to the Moeslund and Granum 2001 survey. — [Lund University record](https://lup.lub.lu.se/search/publication/cbd3c1e0-c321-43fa-bef4-11f8e855675c)

### Inferences
- **The analysis-by-synthesis loop:**
  1. Background subtraction gives a foreground mask.
  2. Render the articulated model (cylinders or superquadrics) per view.
  3. Score silhouette overlap and edge distance.
  4. Search pose space with APF or local optimisation.

  Each part is implementable in C++ with OpenCV (for example the BackgroundSubtractorMOG2 / KNN background subtractors, distance transforms). Cost grows with particles × layers × views × rendering.
- **Why monocular fails.** Silhouettes are ambiguous: left/right limb swaps, depth flips, self-occlusion of the arms in front of the torso. Annealing helps escape local minima but cannot resolve ambiguities the data does not constrain. This matches the reported 1-second monocular failure.
- **Optical flow.** Lucas-Kanade / KLT and Farnebäck flow can propagate points or regions between frames, but they drift on loose clothing and fail on occlusion and motion blur. They are best used as a short-range propagator between user-checked keyframes (see Q5), not as a stand-alone body tracker. This is general domain knowledge; I found no quantified figure in this session.
- **Pictorial structures.** Pictorial structures without learned part detectors reduce to hand-crafted appearance (color or edge templates per limb). They are fragile; the method became competitive only with learned part detectors, which are excluded here.

### Gaps
- Exact mm figures from the Deutscher 2000/2001/2005 papers (cameras, particles, layers, per-frame time) were not retrievable. The PDFs downloaded but could not be text-extracted.
- I found no source quantifying KLT/Farnebäck drift rates (px per second) on human limbs.
- The HumanEva baseline's own error table (mm per camera count) was not retrieved. Only the qualitative "four views needed" was.

## 3. Monocular 3D reconstruction from 2D joints with known bone lengths (Taylor 2000); depth sign ambiguity; weak-perspective vs perspective

### Takeaway
Taylor's method recovers 3D joint positions from 2D joint clicks in one uncalibrated image under scaled orthography, given relative bone lengths. Solutions form a family with one scalar scale parameter plus a binary forward/backward flag per segment, so 2^n candidates for n segments. A human (or extra constraints) must pick the flags. Against OPTOTRAK ground truth, joint angles were accurate to about 5.3° mean and 3.8° median.

### Cited Findings
- **Publication.** Taylor, "Reconstruction of Articulated Objects from Point Correspondences in a Single Uncalibrated Image", CVIU 80(3):349-363, Dec 2000. — [Taylor CVIU 2000 PDF](https://www.cis.upenn.edu/~cjtaylor/PUBLICATIONS/pdfs/TaylorCVIU2000.pdf); [dblp](https://dblp.org/rec/journals/cviu/Taylor00)
- **Assumptions.** Scaled orthographic projection with unknown scale, and known relative segment lengths. No calibrated camera is required. — [Taylor project page](https://www.cis.upenn.edu/~cjtaylor/RESEARCH/projects/Johansson/Johansson.html); [UPenn repository abstract](https://repository.upenn.edu/entities/publication/874cccd7-9ab7-4862-9f81-cbba17121912)
- **Solution structure.** The set of solutions is characterized by a single scalar s and a set of binary flags giving the direction of each segment, toward or away from the camera. Extra constraints such as closure or coplanarity can fix s. — [Taylor project page](https://www.cis.upenn.edu/~cjtaylor/RESEARCH/projects/Johansson/Johansson.html)
- **Accuracy.** Compared with OPTOTRAK measurements, joint-angle errors were 5.27° mean and 3.81° median. — [Taylor project page](https://www.cis.upenn.edu/~cjtaylor/RESEARCH/projects/Johansson/Johansson.html)

### Inferences
- **The core formula.** Under scaled orthography with scale s, a segment of known length l whose endpoints project to image points (u1,v1) and (u2,v2) has relative depth dZ = ±sqrt(l² − ((u1−u2)² + (v1−v2)²)/s²). s must be large enough that every term under the root is non-negative, which gives a lower bound on s. The ± is the per-segment ambiguity. This is the standard reading of Taylor's method; I could not read the paper text to confirm the exact notation.
- **Resolving the sign per segment, for a tool:**
  - (a) The user toggles a flag on keyframes.
  - (b) Temporal continuity: pick the sign that minimises joint-velocity change from the previous frame.
  - (c) Joint-limit constraints, e.g. knees do not hyperextend, elbows bend one way. Classical biomechanical limits, not learned priors.
  - (d) A second camera view, which removes the ambiguity entirely.
- **Failure cases.** When a segment is nearly parallel to the image plane, dZ ≈ 0 and the sign does not matter. When it points at the camera, foreshortening is extreme and small 2D errors give large depth errors.
- **Camera model.** Weak perspective is fine when subject depth variation is small relative to camera distance (roughly a subject 3+ m from a phone). Close-up phone footage with a wide-angle lens violates it. A perspective version needs the intrinsics from Zhang calibration and becomes a small nonlinear least-squares (IK) problem per frame.

### Gaps
- I could not confirm from full text how many user clicks or flag decisions per frame Taylor's experiments needed, or the image resolution used.
- I found no source comparing weak-perspective vs full-perspective errors for this specific method.

## 4. Multi-view triangulation: calibration (Zhang), DLT triangulation, bundle adjustment, phone camera synchronization, number of cameras

### Takeaway
Multi-view is the single biggest robustness lever in classical capture. Zhang's planar-target calibration (chessboard/ChArUco) with OpenCV, linear (DLT) triangulation refined by bundle adjustment, and audio cross-correlation for sync together give a workable phone rig. Literature on the related learned-2D pipeline (Pose2Sim) treats 4 cameras as a tested minimum. Classical markerless trackers also needed about 4 views for stable tracking.

### Cited Findings
- **Zhang calibration.**
  - The method needs only a planar pattern seen in at least two orientations; either the camera or the plane can move freely, and radial lens distortion is modelled. Published in IEEE PAMI 22:1330-1334 (2000). [Zhang 2000 PDF](https://www-users.cse.umn.edu/~hspark/CSci5980/zhang.pdf); [Microsoft Research page](https://www.microsoft.com/en-us/research/project/a-flexible-new-technique-for-camera-calibration-2)
  - Zhang's own retrospective notes the technique may be the most widely used camera calibration algorithm. [Camera Calibration: A Personal Retrospective](https://microsoft.com/en-us/research/wp-content/uploads/2016/11/Camera-Calibration-A-Personal-Retrospective.pdf)
- **Pose2Sim (learned 2D, classical 3D stage) as a practical reference for the calibration, sync and triangulation stages.**
  - Calibration: a chessboard or ChArUco board for intrinsics (target intrinsic error under 0.5 px), plus scene points for extrinsics.
  - Triangulation: weighted, with thresholds on reprojection error and a minimum camera count per frame.
  - Sync: by correlating keypoint vertical speed across cameras.

  — [Pose2Sim GitHub](https://github.com/perfanalytics/pose2sim)
- **Pose2Sim robustness study.** Robust to dark and blurry images, to 1 cm random calibration errors, and to using as few as 4 cameras (4 vs 8 tested). — [Pose2Sim Part 1: Robustness (Sensors 2021)](https://www.mdpi.com/1424-8220/21/19/6530)
- **Pose2Sim accuracy vs marker-based reference.** Sagittal-plane walking errors were 1.5°, 0.90° and 0.19° for its image-degradation, 4-camera and calibration-error conditions. Note these compare against Pose2Sim's own default, not absolute ground truth. The project claims 2-6° joint-angle error overall. — [Pose2Sim Part 2: Accuracy (PMC9002957)](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC9002957/); [Pose2Sim GitHub](https://github.com/perfanalytics/pose2sim)
- **Camera count for classical markerless tracking.** HumanEva found four camera views necessary for stable tracking with its classical APF baseline. — [HumanEva IJCV 2010](https://link.springer.com/article/10.1007/s11263-009-0273-6)
- **Audio sync.**
  - The offset between recordings can be read from the peak of the audio cross-correlation; phase correlation is an alternative. [US8682144B1](https://patents.google.com/patent/US8682144)
  - Onset ("attack") cross-correlation helps when the raw correlation has wide or multiple similar peaks. [US11609737](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11609737)
  - Bryan, Smaragdis and Mysore (ICASSP 2012) cluster and synchronize multi-camera recordings by landmark audio fingerprinting. [Stanford CCRMA ICASSP 2012](https://ccrma.stanford.edu/~njb/research/icassp2012-multicamera.pdf)
- **IMU sync.** Cross-correlating IMU data is another way to get frame-accurate offsets between mobile cameras. — [Accelerometer-assisted frame-accurate synchronization patent](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12170755)

### Inferences
- **Recommended pipeline:**
  1. Per-phone intrinsics, once per phone and zoom setting, with a ChArUco board via OpenCV `calibrateCamera` / aruco.
  2. Extrinsics by waving the board, or a wand with two markers, through the shared volume.
  3. Bundle adjustment over all cameras.
  4. Per-frame DLT triangulation (`cv::triangulatePoints` for 2 views; an SVD-based N-view DLT is easy to write) with RANSAC over view subsets to reject mis-detections.
  5. Optional nonlinear refinement minimising reprojection error.
- **Sync precision.** Audio cross-correlation at 48 kHz resolves the offset to well under a millisecond in principle. Frame-level alignment is limited to half a frame period (about 8 ms at 60 fps) unless sub-frame interpolation of 2D tracks is applied. A visible flash or clap marks the first frame and is a good manual sanity check.
- **Phone-specific error sources:**
  - Variable frame rate.
  - Rolling shutter skew on fast limbs.
  - Optical image stabilization and EIS, which change intrinsics per frame and should be disabled.
  - Auto-focus "breathing", where focal length changes with focus, so focus should be locked.

  These are standard practitioner concerns; I found no sources quantifying them in this session.
- **Camera count.** 2 cameras give 3D, but any occlusion in one view loses that point. 3 cameras tolerate one occlusion. 4 or more give robust full-body coverage, consistent with HumanEva and Pose2Sim. For marker capture with a solo studio, 3-4 phones on tripods around the subject at about 90° spacing is a sensible target.

### Gaps
- I did not find Zhang's own reported reprojection-error numbers (the PDF was not text-readable).
- I found no peer-reviewed study of rolling-shutter or VFR error for phone-based multi-view body capture, or of clap/flash sync accuracy versus genlock.

## 5. Semi-automatic workflows: user keyframes plus algorithmic propagation (rotoscoping and Blender-style tracking); effort per second

### Takeaway
Blender's tracker is a template-matching point tracker (motion models from Loc to Perspective, matched against a keyframe or the previous frame, with a correlation threshold that stops the track on failure). The same pattern applied to body joints (user clicks joints on keyframes, a KLT or template tracker propagates, the user fixes failures) is the most practical classical monocular workflow. I found no published figures on user effort per second of animation.

### Cited Findings
- **Blender motion models.** Loc (default), LocRot, LocScale, LocRotScale, Affine and Perspective. Perspective suits planar features, but Affine is often good enough and gives steadier tracks. — [Blender API MovieTrackingSettings 3.6](https://docs.blender.org/api/3.6/bpy.types.MovieTrackingSettings.html); [Blender manual track tools](https://docs.blender.org/manual/en/3.0/movie_clip/tracking/clip/toolbar/track.html)
- **Blender pattern matching.**
  - Keyframe mode matches against the pattern from the keyed frame: no sliding, but small jumps and possible failure under large deformation.
  - Previous Frame mode matches against the previous frame: handles large transformations but can slide (drift).

  — [Blender manual 2.82 track editing](https://docs.blender.org/manual/en/2.82/movie_clip/tracking/clip/editing/track.html)
- **Blender correlation threshold.** "Correlation min" is the minimum match score (0-1) still treated as a successful track. Lower it if tracks stop too early, raise it if tracks slip. — [Blender manual 2.82 track editing](https://docs.blender.org/manual/en/2.82/movie_clip/tracking/clip/editing/track.html)

### Inferences
- **Tool design:**
  1. The user clicks about 15-20 joints on keyframes.
  2. A pyramidal KLT (OpenCV `calcOpticalFlowPyrLK`) or Blender-style keyframe template tracker propagates forward and backward between keyframes.
  3. Blend forward and backward tracks, weighting each by distance from its keyframe.
  4. Flag frames where correlation drops below a threshold or forward-backward error is large, and ask the user to fix them.
  5. Lift to 3D with Taylor's method (monocular) or triangulation (multi-view), with bone-length constraints and per-segment sign flags.
- **Why this works.** Keyframe-referenced matching limits drift, and forward-backward consistency is a standard classical error check.
- **Where it fails.** Joints are not textured planar features. Elbows and knees under clothing have weak texture and change appearance as limbs rotate, so expect frequent re-keying. Brightly colored joint markers (tape) make the tracker far more reliable.
- **Effort.** No sourced number exists. As a planning estimate, keyframes every 5-15 frames with re-keying on fast motion means minutes to tens of minutes of user time per second of animation monocularly, much less with markers plus multi-view. This is an estimate, not a cited figure.

### Gaps
- I found no published measurement of rotoscoping or keyframe-tracking effort (person-minutes per animation-second) for body motion.
- I did not verify the Blender manual's latest-version text (docs.blender.org returned 403 on the current manual page); the 2.82/3.0 manual pages and the 3.6 API were used instead.

## 6. Best quality per effort for a solo/small studio with phones and a laptop, no mocap suit

### Takeaway
Ranked by quality per effort:
1. Multi-view (3-4 phones) with high-contrast body markers (colored dots or retroreflective tape plus phone flash/torch, a few ArUco/AprilTag plates on rigid segments for identity), calibrated with ChArUco, audio-synced, triangulated and solved with a skeleton template.
2. Multi-view markerless joint clicking on keyframes with tracker propagation and triangulation.
3. Monocular keyframe tracking plus Taylor-style lifting with user-resolved depth flags.
4. Fully automatic markerless silhouette/APF fitting, which is not viable monocularly and fragile even with 4 views.

### Cited Findings
- **Commercial-pipeline evidence.** Marker labelling via skeleton templates and gap filling via interpolation or rigid-body relationships are well-proven, fully algorithmic steps. — [OptiTrack Labeling](https://docs.optitrack.com/motive/labeling); [OptiTrack Data Editing](https://docs.optitrack.com/v3.0/motive/data-editing); [Vicon Nexus skeleton templates](https://info.vicon.com/hubfs/software/nexus-native-skeleton-templates.pdf)
- **Markerless evidence.** Classical markerless tracking reached about 41 mm with 3 cameras and failed after about 1 s with 2 cameras or monocular. — [Balan et al. 2005](https://www.cs.ubc.ca/~lsigal/Publications/balan05evaluation.pdf) via [Darby thesis](https://bmva-archive.org.uk/theses/2010/2010-darby.pdf); [HumanEva](https://link.springer.com/article/10.1007/s11263-009-0273-6)
- **Monocular lifting evidence.** Taylor-style lifting gives about 4-5° joint-angle error when the user supplies 2D joints and resolves the flags. — [Taylor project page](https://www.cis.upenn.edu/~cjtaylor/RESEARCH/projects/Johansson/Johansson.html)
- **Contrast with ML.** Learned 2D detectors (OpenPose etc.) plus classical triangulation (Pose2Sim) reach 2-6° joint-angle error with 4 or more cameras. That is the ML benchmark a no-ML tool competes against, and markers are what close the gap without learning. — [Pose2Sim GitHub](https://github.com/perfanalytics/pose2sim)

### Inferences
- **Marker detection.** Colored stickers are cheap; retroreflective tape lit by the phone torch gives near-binary blobs that are easy to threshold, like commercial IR systems. This is a plausible design inference, not something tested in a source.
- **The labelling problem.** Plain dots are identical, so labelling (which dot is which joint) is the main algorithmic challenge. Mitigations:
  - (a) Distinct colors per limb.
  - (b) Fiducials on pelvis, chest and head to seed identity.
  - (c) A user-labelled first frame plus 3D nearest-neighbour tracking with skeleton-template constraints (the OptiTrack "label hip first" heuristic).
- **Output path.** Once 3D marker trajectories exist, fit a skeleton by per-segment rigid fit (Kabsch/SVD on 3+ markers) or least-squares IK. Then filter (e.g. Butterworth or Savitzky-Golay low-pass) and export joint rotations. This keeps the C++ tool dependent only on OpenCV (aruco, calib3d, video) and a small least-squares solver such as Ceres or Eigen.
- **Monocular mode.** Keep it as a fallback "rotoscope" mode with explicit user effort; do not promise automatic quality.

### Gaps
- No source directly compares phone-based marker capture to commercial optical mocap accuracy. Expect cm-level rather than sub-mm accuracy, but this is unverified.
- No sourced end-to-end effort or time figures exist for any of these workflows on a solo setup.
