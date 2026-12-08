# Skeletal Animation Compression and Compact Binary Format Design (.chaos)

## ACL (Animation Compression Library): algorithm, benchmarks, Unreal integration

### Takeaway
ACL is the current reference design. It uses uniform sampling (no key reduction), constant/default track stripping, per-clip and per-segment range reduction, segments of about 16 samples, and a variable bit rate per track per segment. Bit rates are picked greedily against an object-space virtual-vertex error, with a default threshold of 0.01 cm. On CMU it reaches about 21:1 with a max error of 0.01 cm, and it is the default codec in Unreal Engine 5.3+.

### Cited Findings
- ACL is header-only C++11 with no external dependencies and an MIT license. It uses a game-provided allocator and assert macro. Its stated priorities are, in order: minimal artifacts, fast decompression, then small memory footprint. "Decompression speed will not be sacrificed for a smaller memory footprint." — [ACL GitHub](https://github.com/nfrechette/acl)
- CMU benchmark, ACL v2.2.0: 2534 clips, 44 bones, 24 FPS, 9h 49m 37.58s in total. Raw 1429.38 MB (10 float32 per bone per sample) compresses to 66.58 MB, a ratio of **21.47:1**. Max error is 0.0100 cm (default threshold 0.01 cm), the 99th percentile error is 0.0092 cm, and compression took 2m51s. v2.1.0 got 21.77:1 but had a max error of 0.0495 cm. v2.0.0 got 19.81:1. — [ACL CMU performance](https://github.com/nfrechette/acl/blob/develop/docs/cmu_performance.md)
- Ratios on larger datasets: CMU 20.13:1 (71.00 MB), Paragon 20.52:1 (4276 MB to 208 MB), and Fortnite **36.66:1** (17.7 GB to 483.5 MB). — [Animation Data in Numbers](https://nfrechette.github.io/2020/08/09/animation_data_numbers/)
- Sub-track states, as default / constant / animated: CMU 34.09% / 52.29% / 13.62%, Paragon 37.26% / 43.95% / 18.78%, Fortnite 42.01% / 50.33% / 7.66%. Translations are mostly constant (CMU 95.46%), and scale is about 97-100% default. — [Animation Data in Numbers](https://nfrechette.github.io/2020/08/09/animation_data_numbers/)
- Each segment holds about 16 samples per track. The median compressed clip is about 15 KB (CMU 15.42 KB). The size breakdown on CMU is clip metadata 5.94%, segment metadata 8.78%, and animated segment data 85.13%. — [Animation Data in Numbers](https://nfrechette.github.io/2020/08/09/animation_data_numbers/)
- Variable bit rate: each component can be stored at 0, 3, 4, …, 16, or 23 bits. A rate of 0 means constant within the segment, with the value stored in the range data at 16 bits per component. 23 bits is reserved for rare cases such as world-space cinematic root tracks. — [Advanced Quantization](https://nfrechette.github.io/2017/03/12/anim_compression_advanced_quantization/)
- Bit rate selection uses two phases. Phase 1 lowers all non-root tracks together while the error stays under the threshold. Phase 2 then lowers each track individually. The result is a local minimum. Processing from leaf bones toward the root saved about 2% more memory. A full keyframe typically fits in 2-5 cache lines, and unaligned reads were acceptable on x64 with SSE. — [Advanced Quantization](https://nfrechette.github.io/2017/03/12/anim_compression_advanced_quantization/)
- Technique list from the blog series: constant tracks, range reduction, uniform segmenting, simple and advanced quantization, sub-sampling, linear sample reduction, curve fitting, signal processing, error compensation, bind pose additive and stripping, clip metadata packing, progressive streaming, and looping clips. — [Animation compression table of contents](https://nfrechette.github.io/2016/10/21/anim_compression_toc/)
- Decompression timings for `decompress_pose` on an iPad Pro 10.5" (cold cache, forward playback): CMU 104_30 (44 bones, 11 s) took **0.670 µs**, Trooper_1 took 2.049 µs, and Trooper_Main took 22.123 µs. Random access costs about the same as forward playback (0.718 µs). — [ACL decompression performance](https://github.com/nfrechette/acl/blob/develop/docs/decompression_performance.md); clip details from [ACL decompression baseline](https://nfrechette.github.io/2018/05/11/acl_decompression_baseline)
- Against Unreal's codecs, using the ACL UE plugin 0.1.0 vs UE 4.19.2 on CMU: 70.60 MB vs 99.94 MB, 20.25:1 vs 14.30:1, and max error 0.0722 cm vs 0.0996 cm. ACL 1.1 on Paragon was 1.7x smaller, 3x more accurate, and up to 4.8x faster to decompress. A 2019 release reported decompression 1.6x faster on desktop and 2.3x faster on a Samsung S8. — [ACL v1.1.0 blog](https://nfrechette.github.io/2018/09/08/acl_v1.1.0/); [nfrechette page5](https://nfrechette.github.io/page5) (these figures come from search snippets, not a full page read)
- Unreal: ACL ships as the default bone codec ("Anim Compress ACL") from **UE 5.3**. There is also a "Safest" variant for near-raw fidelity, and compression levels trade compression time for size. Animations imported before 5.3 keep their old codec. — [Epic: ACL in Unreal Engine](https://dev.epicgames.com/documentation/unreal-engine/animation-compression-library-in-unreal-engine); [ACL in UE 5.3](https://nfrechette.github.io/2023/09/17/acl_in_ue); [UE forum](https://forums.unrealengine.com/t/ue-5-3-and-acl-integration/1287221)

### Inferences
- CMU raw throughput is 44 bones × 40 B × 24 fps = 42,240 B/s, which matches 1429.38 MB / 35,378 s. ACL's 66.58 MB over the same time works out to about **1.9-2.0 KB/s for a 44-bone character at 24 fps**.
- Scaling to a 50-bone humanoid at 30 fps: raw TRS float32 is 50 × 40 × 30 = **60,000 B/s**. At roughly 20:1 ACL-style compression, expect about **3 KB/s**. Fortnite-like data with more constant tracks could get closer to 1.6 KB/s.
- The biggest wins are structural, not bit-level. About 85% of sub-tracks in typical data are default or constant, so classifying tracks per clip (default, constant, animated) and storing bitsets is the first thing .chaos should do.
- A simple decoder fits in C#: per segment it reads a bit-rate table plus range data, then unpacks fixed-width bitfields. That keeps decode in the microsecond range and suits mobile and Unity Burst.

### Gaps
- No absolute ACL decompression timings for Android or Pixel were readable as text (graphs only).
- The ACL binary file format document was not fetched, so its exact header and segment layout were not verified.

## Quaternion compression (smallest-three, 48/32-bit) and translation/scale quantization

### Takeaway
Drop one quaternion component. Smallest-three (a 2-bit index plus three components in ±1/√2) is the strongest fixed-rate scheme. Unreal's "drop W, force W ≥ 0" family uses 48 bits (16:16:16) or 32 bits (11:11:10). Range reduction (min/extent per clip or segment) before quantization is what makes 8-16 bits per component sufficient.

### Cited Findings
- Smallest-three: send a 2-bit index for the largest component. Negate the quaternion so that component is positive, which removes the need for a sign bit. The other three components lie in [-1/√2, +1/√2]. With 9 bits each, an orientation takes 2 + 27 = **29 bits** (versus 128), with no visible artifacts in that networked physics demo. — [Gaffer on Games: Snapshot Compression](https://gafferongames.com/post/snapshot_compression/)
- Position quantization in the same article: 512 values per meter (about 2 mm), 18-bit x/y and 14-bit z, for 50 bits per position versus 96. — [Gaffer on Games](https://gafferongames.com/post/snapshot_compression/)
- Unreal 4 rotation formats: Float96 (3×32), Fixed48 (3×16), IntervalFixed32 (11-11-10 with range reduction), Fixed32 (11-11-10), Float32 (a custom 3-bit exponent minifloat, semi-deprecated), and Identity. All drop W and force it positive. Translation and scale use None/Float96 or IntervalFixed32. Single-key tracks stay at full precision. — [Frechette: Unreal 4 case study](https://nfrechette.github.io/2017/01/11/anim_compression_unreal4/)
- Simple quantization: normalize the value to its range, scale, and round to N bits. Symmetrical arithmetic rounding is recommended. Unsigned storage is preferred because signed 16-bit has an asymmetric range. Float32 precision caps useful quantization at about 19 bits. 16 bits is common for rotations and for range-reduced translation and scale; 12 bits is sometimes used with key reduction. 50 tracks × 3 components × 16 bits = 300 bytes per keyframe, or 5 cache lines. — [Simple Quantization](https://nfrechette.github.io/2016/11/15/anim_compression_quantization/)
- glTF's EXT_meshopt_compression quaternion filter: three components as K-bit signed normalized values (4 ≤ K ≤ 16), scaled by √2, with the dropped component's index in the low 2 bits of a 4th 16-bit lane. That is 8 bytes per quaternion before byte-wise entropy coding. Translation and scale use an exponential filter (8-bit exponent plus 24-bit mantissa, with one shared exponent per vector recommended). Rotations are recommended as 16-bit normalized. — [EXT_meshopt_compression](https://github.com/KhronosGroup/glTF/blob/main/extensions/2.0/Vendor/EXT_meshopt_compression/README.md)
- Unity stores rotations as four separate curves. Dropping W or the largest component would save 25% of rotation memory. — [Frechette: Unity 5 case study](https://nfrechette.github.io/2017/01/30/anim_compression_unity5/)

### Inferences
- Approximate worst-case per-component step for smallest-three over a range of 2/√2 ≈ 1.414: about 0.0028 at 9 bits, 0.00069 at 11 bits, and 0.0000216 at 16 bits. Angular error is on the order of 2× the component error in radians. At 9 bits that is about 0.3°, and at 16 bits about 0.0025°. This is derived from the stated ranges, not from a cited measurement.
- Recommended default for .chaos: smallest-three at 3×10 + 2 = 32 bits per raw rotation for a fixed-rate fallback mode. The main mode would use per-segment range-reduced, drop-W, variable-bit storage the way ACL does. Range reduction makes drop-W competitive because the per-segment range is small.
- Hips (root) translation needs more bits or a larger range than the other bones. Other bone translations are usually constant (95% on CMU) and can be stored once per clip or taken from the bind pose.

### Gaps
- No published closed-form error bound for 48-bit and 32-bit Unreal formats was found. Only the bit splits are documented.

## Curve fitting, keyframe reduction, wavelet/PCA (Arikan 2006) vs uniform sampling + quantization

### Takeaway
Key reduction and curve fitting (Unity, old Unreal) save memory but make decompression slower because of key searches or cursors. They are usually measured in local space, which causes foot sliding. Arikan's Bézier + clustered PCA approach gets about 30:1 on mocap databases but must decode 16-32 frame blocks at about 1.2 ms per frame. ACL's uniform sampling + variable quantization matches those ratios at roughly 1000x faster decode, which favors uniform sampling for a mobile runtime.

### Cited Findings
- Unity has three internal track encodings. Legacy curves are slow. Streaming curves are Hermite segments with an 8-byte interval header, full-float control points plus an index, sorted by time then track, and decoded with a cursor for fast forward playback. Dense curves hold raw fixed-rate samples with no quantization. "Optimal" picks dense or streaming per track. — [Frechette: Unity 5](https://nfrechette.github.io/2017/01/30/anim_compression_unity5/)
- Unity's settings are Off, Keyframe Reduction, and Optimal (Generic and Humanoid only). Rotation Error is in **degrees** (a key is removed if Angle(value, reduced) < error). Position and Scale Error are **percentages of the value magnitude**, so large values with small variance get over-reduced. — [Unity Manual: Animation Clip import](https://docs.unity.com/en-us/engine/current/manual/assets-and-media/asset-types/models/importing/class-animation-clip)
- Unity critique: one threshold per track type forces the strictest bone's requirement onto every bone. Errors are measured in local space, and users report foot sliding. Full 32-bit precision is excessive. — [Frechette: Unity 5](https://nfrechette.github.io/2017/01/30/anim_compression_unity5/)
- Unreal 4 key reduction: Remove Linear Keys, Remove Every Second Key, Remove Trivial Keys, Compress Each Track Independently, and Automatic, which brute-forces 35 variations. Its local-space error plus a partial leaf virtual-vertex check misses the error on intermediate bones. Data is laid out per track, so there is a cache miss per track, and there is no cursor for key search. — [Frechette: Unreal 4](https://nfrechette.github.io/2017/01/11/anim_compression_unreal4/)
- Arikan 2006 (SIGGRAPH) splits motion into 16-32 frame clips. It tracks 3 virtual markers per joint (more linear than joint angles), fits cubic Bézier curves, and applies clustered PCA. Contacts such as feet are compressed separately with a JPEG-like codec so they stay planted. About 6.5 h of mocap shrank from roughly 1080 MB to **35.5 MB** (about 30:1). Decompression takes about 1.2 ms per frame, roughly 7x real time at 120 fps, and decoding one frame requires decoding the whole 16-32 frame block. — [SIGGRAPH history: Arikan 2006](https://history.siggraph.org/?p=113579); [UBC reading group notes](https://cs.ubc.ca/wiki/do/view/Imager/CADiscussMay19)
- Wavelet codecs follow four steps: pre-process, transform, quantize (8-16 bits per coefficient by sub-band), and entropy code. Frechette judges them "far too slow to decompress, too complex… for the results". — [Signal Processing](https://nfrechette.github.io/2016/12/19/anim_compression_signal_processing); [Simple Quantization](https://nfrechette.github.io/2016/11/15/anim_compression_quantization/)
- Frechette's blog series includes a four-part "Pitfalls of linear sample reduction" (2019). ACL dropped key reduction in favor of uniform segments. — [ToC](https://nfrechette.github.io/2016/10/21/anim_compression_toc/)
- Hypothetically stripping 25%, 50%, or 70% of animated frames shrinks the total by only 1.27x, 1.74x, or 2.47x on CMU, because metadata and constant tracks dominate what remains. — [Animation Data in Numbers](https://nfrechette.github.io/2020/08/09/animation_data_numbers/)

### Inferences
- The Arikan-style ratio (~30:1) is only modestly better than ACL (~21:1 at 0.01 cm, ~37:1 on Fortnite). It costs block decode and PCA basis storage, so it suits archival storage rather than runtime.
- One viable .chaos option is an optional sub-sampling or "frame stripping" tier for low-priority clips, layered on uniform segments, instead of irregular keys.

### Gaps
- Published byte-per-second numbers for Unity "Optimal" on a standard humanoid dataset were not found. Frechette notes Unity is closed source and provides no measurements.
- The exact error figures for the Arikan paper were not read (only the abstract and secondary notes).

## Error metrics: local rotation error vs object-space/virtual-vertex error, hierarchy propagation

### Takeaway
Measure error in object space using virtual vertices at a skin-like distance from each bone (2-10 cm for character bones, 1-10 m for root and camera). Use two orthogonal vertices and take the max. Local-space angle thresholds (Unity, UE4) cannot bound end-effector error because parent errors accumulate down the chain.

### Cited Findings
- Virtual vertices sit at a fixed distance from each bone and are transformed by the raw and compressed object-space transforms. The distance between the two results is the error. Two orthogonal vertices, such as (0,0,d) and (0,d,0), are used to avoid hiding error along the rotation axis. — [Simulating mesh skinning](https://nfrechette.github.io/2016/11/01/anim_compression_accuracy/)
- Suggested distances: 2-10 cm for most character bones, and 1-10 m for root, camera, or large objects. Rotation and scale error grow with distance. — [Simulating mesh skinning](https://nfrechette.github.io/2016/11/01/anim_compression_accuracy/)
- Removing a pelvis key can cause large error at the fingertip. Local-space metrics force overly conservative thresholds and therefore more memory. — [Simulating mesh skinning](https://nfrechette.github.io/2016/11/01/anim_compression_accuracy/)
- ACL's default threshold is 0.01 cm (0.1 mm) in object space. — [ACL CMU performance](https://github.com/nfrechette/acl/blob/develop/docs/cmu_performance.md)
- A later refinement, "dominance based error estimation" (2023), exists in the series. — [ToC](https://nfrechette.github.io/2016/10/21/anim_compression_toc/)

### Inferences
- For .chaos, the encoder should compute per-bone virtual-vertex error after full forward kinematics, and optimize leaf to root. Per-bone shell distances can be authored or derived from mesh bounds. A per-bone "precision class" override (hands, feet, head) is cheap to add.
- 0.01 cm is cinematic-grade. A mobile game could likely use 0.05-0.1 cm for further savings. This needs validation by visual testing.

### Gaps
- The details of dominance-based error estimation were not read.

## Effector-only data (hands/feet/hips/head) vs full joint rotations + runtime IK

### Takeaway
No benchmark comparing effector-only storage to full joints was found. Arikan's handling of contacts as a separate high-fidelity stream, plus marker-based storage, is the closest precedent. Because only 8-19% of sub-tracks are animated in real data, full-joint ACL-style storage is already small. Effector-only storage gives a modest additional saving at the cost of IK runtime and solution ambiguity (elbows, knees, spine).

### Cited Findings
- Arikan compresses environmental contacts (feet) separately so they stay fixed after decompression. Joints are represented as 3 virtual markers each, and joint angles are recovered by a least-squares fit. — [SIGGRAPH history: Arikan 2006](https://history.siggraph.org/?p=113579); [UBC notes](https://cs.ubc.ca/wiki/do/view/Imager/CADiscussMay19)
- Animated sub-tracks make up only 13.62% (CMU), 18.78% (Paragon), and 7.66% (Fortnite) of all sub-tracks. — [Animation Data in Numbers](https://nfrechette.github.io/2020/08/09/animation_data_numbers/)

### Inferences
- Rough sizing: 6 effectors (hips, head, 2 hands, 2 feet) × (position 3 + rotation 3 drop-W) = 36 components, versus about 50 bones × 3 rotation components + hips position, roughly 153 components. That is about 4x fewer components, but extra bits are needed because world-space effector positions span a larger range than local rotations. A net saving of about 2-3x on the animated stream seems plausible.
- IK cannot reproduce spine curvature, fingers, shoulder shrugs, or elbow and knee swivel without extra hint channels (pole vectors). The recommended hybrid is to store full-joint quantized rotations and add optional effector "contact" channels (foot and hand locks), so runtime IK only corrects drift instead of reconstructing the whole pose.
- Effector-only storage also makes the error metric trivially object-space for the effectors themselves, but error on non-effector joints becomes unbounded.

### Gaps
- No published size or quality benchmark of effector-only plus IK reconstruction versus full joints was found.

## Existing formats: BVH, glTF 2.0, FBX, Unity AnimationClip, Unreal

### Takeaway
glTF stores per-channel samplers (time input plus value output accessors) and can be shrunk with 16-bit normalized quaternions and the meshopt filters and byte codec. Unity and Unreal store engine-internal curve or quantized formats, with ACL the state of the art. Raw float TRS for a 50-bone, 30 fps humanoid is about 60 KB/s. BVH text is of similar or larger size.

### Cited Findings
- glTF with meshopt: recommended steps are to remove redundant keys or resample uniformly, collapse constant tracks to one key, use 16-bit normalized rotations plus the QUATERNION filter, the EXPONENTIAL filter for translation and scale, and no filter (or a 23-bit-mantissa exponential) for time. Data is stored in ATTRIBUTES mode. Decoders reach about 1 GB/s with WebAssembly SIMD. The output is byte-wise compatible with gzip. — [EXT_meshopt_compression](https://github.com/KhronosGroup/glTF/blob/main/extensions/2.0/Vendor/EXT_meshopt_compression/README.md)
- Unity: dense, streaming, or legacy curves, with rotations as four float curves. — [Frechette: Unity 5](https://nfrechette.github.io/2017/01/30/anim_compression_unity5/)
- Unreal: the UE4 formats are listed above. ACL is the default since UE 5.3. — [Unreal 4](https://nfrechette.github.io/2017/01/11/anim_compression_unreal4/); [ACL in UE 5.3](https://nfrechette.github.io/2023/09/17/acl_in_ue)
- Raw size definition: bones × samples × 10 × sizeof(float). — [Animation Data in Numbers](https://nfrechette.github.io/2020/08/09/animation_data_numbers/)

### Inferences
- Approximate per-second sizes for a 50-bone humanoid at 30 fps:
  - Raw TRS float32: about 60 KB/s.
  - Rotation-only float quaternions plus hips position: (50×16 + 12) × 30 ≈ 24 KB/s.
  - glTF with 16-bit normalized quaternions (8 B per rotation) plus float time: about 12-13 KB/s before meshopt/gzip.
  - BVH (ASCII, 3 Euler channels per joint plus 6 for root, about 156 numbers at about 8-10 characters): about 37-47 KB/s.
  - ACL-class: about 2-3 KB/s.
  - Unity "Optimal": unknown, likely between glTF and raw because it uses full floats (see Gaps).
- FBX stores animation curves (time/value keys with tangents) per property in a binary node tree. It is an interchange format and not suitable for runtime.

### Gaps
- The glTF core spec animation section (interpolation modes, accessor types) and the GLB layout were not successfully fetched. Details such as GLB's 12-byte header, 'glTF' magic, and 4-byte chunk alignment come from background knowledge, not from cited text here.
- No authoritative per-second numbers for Unity Optimal, FBX, or BVH were found. The figures above are computed.

## Binary format design rules: header, chunks, checksums, endianness, alignment, entropy coding

### Takeaway
Use a PNG/RIFF-style layout: an 8-byte magic chosen to detect transfer corruption, then versioned chunks with length, type, payload, and CRC. Encode critical vs ancillary in the type so old decoders can skip unknown chunks. For .chaos, prefer little-endian and 4- or 16-byte aligned payloads so they can be memory-mapped and decoded without copying. Generic entropy coding (zstd/LZ4) on top of ACL-style bit-packed data is an optional storage/download layer, not a runtime format.

### Cited Findings
- PNG signature `89 50 4E 47 0D 0A 1A 0A`: the non-ASCII byte plus CR LF and ^Z detect text-mode transfer corruption early. — [PNG spec (W3C, 3rd ed.)](https://www.w3.org/TR/png-3/)
- PNG chunk layout: a 4-byte length (data only, ≤ 2^31−1), a 4-byte type, the data, and a 4-byte CRC-32 over type and data. Type letter case encodes properties: 1st letter critical/ancillary (decoders may skip lowercase), 2nd public/private, 3rd reserved, 4th safe-to-copy. CRC-32 uses the gzip polynomial. PNG integers are big-endian. — [PNG spec](https://www.w3.org/TR/png-3/)
- Entropy coding after quantization exploits values clustered near zero. Generic coders (zlib, Huffman, arithmetic) or RLE of zeros are typical. Frechette considers heavy entropy coding too slow and complex for runtime. ACL relies on range reduction, segmenting, constant tracks, and a small set of bit rates. — [Signal Processing](https://nfrechette.github.io/2016/12/19/anim_compression_signal_processing)
- meshopt keeps its bitstream byte-oriented so gzip-style compression can be layered on, and notes gzip decompression is much slower than its own decoders. — [EXT_meshopt_compression](https://github.com/KhronosGroup/glTF/blob/main/extensions/2.0/Vendor/EXT_meshopt_compression/README.md)
- ACL's metadata overhead is 15-23% of total size (clip plus segment metadata), so header and table design matters. There is a dedicated "clip metadata packing" post. — [Animation Data in Numbers](https://nfrechette.github.io/2020/08/09/animation_data_numbers/); [ToC](https://nfrechette.github.io/2016/10/21/anim_compression_toc/)

### Inferences
- Suggested .chaos layout:
  - Header: an 8-byte magic in PNG style (for example `0x89 'C' 'H' 'A' 'O' 'S' 0x0D 0x0A`), u16 major and minor version, u32 flags, u32 total size, u32 header checksum.
  - Chunk table: FourCC, offset, size, and flags, with the critical/ancillary bit as in PNG.
  - Chunks such as SKEL (bone names hash, parents, bind pose), TRAK (track classification bitsets plus constant values), SEGM (per-segment bit-rate table, range data, and bit-packed samples), CURV (float curves/events), and META.
- Use little-endian, unlike PNG, because ARM and x86 are both LE and this allows zero-copy reads in C# via `MemoryMarshal`/`NativeArray`. Align chunk payloads to 16 bytes for SIMD and Burst loads, and pad bitstreams to a multiple of 4 or 8 bytes so the decoder can read u32/u64 without bounds checks.
- Checksums: xxHash3/XXH64 per chunk is much faster than CRC-32 for load-time validation. Verify only in debug or on download and skip in release memory-mapped loads. This is a design suggestion; no xxHash source was fetched.
- Forward compatibility: unknown ancillary chunks are skipped, unknown critical chunks fail loudly, and the minor version bumps only for added ancillary chunks or fields appended to chunk tails.
- zstd/LZ4 on top of bit-packed variable-rate data will likely give limited gains, because bit-packing removes byte alignment. Apply them as a container/transport layer (asset bundles) rather than in-format. If used, they suit metadata and constant-value tables more than packed samples. This is not quantitatively verified.

### Gaps
- No published measurement of zstd/LZ4 ratios on ACL-compressed or quantized animation streams was found.
- xxHash and zstd/LZ4 documentation was not fetched within the tool-call budget.
