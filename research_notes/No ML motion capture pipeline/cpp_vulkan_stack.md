# C++ / Vulkan Technology Stack for a No-ML Motion Capture Desktop App (macOS M4 Pro, portable to Windows/Linux)

Research date: 2026-12-08. Conventions: items under "Cited Findings" were verified against a fetched page or search result this session. Items marked "(prior knowledge, not re-verified)" in Inferences come from training data (cutoff mid-2026) and should be checked against the linked repo before relying on them.

## Video decoding (FFmpeg, licensing, VideoToolbox, alternatives, timestamps/VFR)

### Takeaway
FFmpeg (current major line 8.x; 8.1 "Hoare" released 2026-03-16) is the portable choice. Build it **LGPL-only** (no `--enable-gpl`, no `--enable-nonfree`, no libx264) and **link dynamically** to keep the app's own code under any license; use VideoToolbox hwaccel on macOS. Decode-only use doesn't need any GPL component.

### Cited Findings
- FFmpeg is LGPL v2.1+, but optional GPL parts exist; "If those parts get used the GPL applies to all of FFmpeg." GPL triggers: `--enable-gpl`, `--enable-nonfree` (avoid), GPL external libs such as libx264 — [FFmpeg License and Legal Considerations](https://ffmpeg.org/legal.html)
- The LGPL checklist includes dynamic linking (DLLs on Windows), distributing exact matching FFmpeg source plus any diff and the configure line, hosted on the same server as the binary, attribution in the About box and EULA, removing reverse-engineering bans from the EULA, not obfuscating DLL names, and confirming no GPL libraries are used — [FFmpeg legal](https://ffmpeg.org/legal.html)
- FFmpeg 8.0 "Huffman" shipped 2025-08-22, adding Vulkan compute codecs (FFv1 encode/decode, ProRes RAW decode) on any Vulkan 1.3 implementation, VP9 Vulkan hwaccel decode and AV1 Vulkan encode — [OMG! Ubuntu](https://omgubuntu.co.uk/2025/08/ffmpeg-8-vulkan-compute-codecs-professional-video); [FFmpeg-devel 8.0 announcement](https://ffmpeg.org/pipermail/ffmpeg-devel/2025-August/347856.html)
- FFmpeg 8.1 "Hoare" released 2026-03-16 with more Vulkan acceleration (ProRes, DPX), D3D12 H.264/AV1 encode, EXIF parsing, and JPEG XS via libsvtjpegxs — [Phoronix](https://phoronix.com/news/ffmpeg-8.1-released); [Debian copy of RELEASE_NOTES](https://sources.debian.org/src/ffmpeg/7%3A8.1-3/RELEASE_NOTES)
- One Japanese article reports point release 8.1.2 on 2026-06-17 (single source, not verified) — [issoh.co.jp](https://www.issoh.co.jp/tech/details/11447/)

### Inferences
- **API flow** (prior knowledge, not re-verified): `avformat_open_input` → `avformat_find_stream_info` → `av_find_best_stream` → `avcodec_alloc_context3` + `avcodec_parameters_to_context` → `avcodec_open2` → loop `av_read_frame` / `avcodec_send_packet` / `avcodec_receive_frame` (handle `AVERROR(EAGAIN)` and `AVERROR_EOF`, then drain with a null packet) → `sws_scale` or a GPU shader to convert to RGB or grayscale.
- **Hardware decode** (prior knowledge): create `AV_HWDEVICE_TYPE_VIDEOTOOLBOX` with `av_hwdevice_ctx_create`, set `codec_ctx->hw_device_ctx`, pick `AV_PIX_FMT_VIDEOTOOLBOX` in a `get_format` callback, then copy to system memory with `av_hwframe_transfer_data`, which typically gives NV12. Zero-copy into Vulkan from a CVPixelBuffer/IOSurface is not straightforward under MoltenVK or KosmicKrisp, so plan for one CPU copy per frame. At 1080p that is about 3 MB per frame for NV12, which is cheap on M4 Pro unified memory.
- **Exact timestamps / VFR** (prior knowledge): use `frame->best_effort_timestamp` or `frame->pts` multiplied by `stream->time_base`, not frame index ÷ fps. Store the integer pts and the time_base rational in the output file and never accumulate floats. Phone footage is often VFR, so per-frame time must flow through the pipeline. Seek with `av_seek_frame(..., AVSEEK_FLAG_BACKWARD)`, then decode forward to the exact target pts, because seeks land on keyframes.
- **Corrupt input** (prior knowledge): every libav call returns a negative `AVERROR`. Convert it with `av_strerror` into an error value, set `AVFormatContext::interrupt_callback` for cancellation, and consider `err_detect` flags. Treat decode errors on a single packet as skippable and log a dropped-frame gap rather than aborting the whole job.
- **Alternatives:** AVFoundation (`AVAssetReader`) is mac-only and gives exact `CMTime` with native VideoToolbox, but it breaks portability; it could serve as a fallback backend behind an interface. GStreamer is LGPL with a plugin-based licence mix and is heavier to bundle. FFmpeg is the pragmatic default.
- vcpkg's `ffmpeg` port builds LGPL by default unless you enable gpl features. Verify that the port's feature list excludes `gpl`, `x264` and `x265`.

### Gaps
- The FFmpeg hwaccel wiki (trac.ffmpeg.org/wiki/HWAccelIntro) was blocked by bot protection, so VideoToolbox codec coverage and API details above are not re-verified this session.
- Whether FFmpeg's Vulkan hwaccel decode works on MoltenVK or KosmicKrisp: no source found. It is likely unavailable because Apple drivers don't expose Vulkan Video extensions; this is unconfirmed.

## Image I/O for image sequences

### Takeaway
Use stb_image (public domain/MIT) for simple PNG/JPEG reading. Use libjpeg-turbo + libpng (BSD-style/zlib-style) when speed matters, and OpenImageIO (Apache 2.0) only if EXR, 16-bit or float images or wide format support is needed.

### Cited Findings
- No fetched source this session.

### Inferences
- (prior knowledge, not re-verified) stb_image is single-header, dual-licensed public domain / MIT ([repo](https://github.com/nothings/stb)), and is not hardened against malicious input. Fuzz any path that loads it or confine it to trusted data.
- (prior knowledge) libjpeg-turbo uses IJG + Modified BSD + zlib licences. libpng uses the PNG Reference Library License (permissive). OpenImageIO is Apache 2.0 but drags in many dependencies (OpenEXR, Imath, etc.).
- If OpenCV is already a dependency, `cv::imread` (imgcodecs module) covers PNG/JPEG/TIFF without adding another library.

### Gaps
- Current versions and licences for these libraries were not verified this session.

## Classical computer vision (OpenCV, Eigen, Ceres)

### Takeaway
OpenCV is Apache 2.0 (4.5.0+). OpenCV 5.0 (June 2026) restructured modules: calib3d split into `3d`, `calib` and `stereo`, and ML/G-API moved to contrib. Build only the needed modules with `BUILD_LIST`. Ceres is New BSD, but its licence depends on the optional dependencies you enable. Eigen is MPL2.

### Cited Findings
- OpenCV ≥ 4.5.0 is Apache 2 licensed — [OpenCV license change](https://opencv.org/opencv-is-to-change-the-license-to-apache-2/)
- OpenCV 5.0 released around 2026-06-04 to 06-06 with a rewritten DNN engine — [Phoronix](https://phoronix.com/news/opencv-5.0-released) (page 403 on fetch; date from search snippet); [DEV review](https://dev.to/andrew-ooo/opencv-5-review-new-dnn-engine-llms-and-80-onnx-coverage-1jjp)
- In 5.0 the calib3d module is split into `3d`, `calib` and `stereo` — [heise](https://heise.de/-11326252)
- In 5.0 OpenVX support was removed, and G-API and the classic ML module moved to opencv_contrib — [Linuxiac](https://linuxiac.com/?p=213805)
- Ceres itself is New BSD, but optional dependencies "can affect the resulting license of Ceres if built with them enabled" — [Ceres license docs](https://ceres-solver.readthedocs.io/latest/license.html)
- Ceres 2.2 requires a fully C++17-compliant compiler, and SuiteSparse is optional but required for some features — [Ceres installation docs](https://ceres-solver.googlesource.com/ceres-solver/+/master/docs/source/installation.rst)
- Eigen is MPL2. Defining `EIGEN_MPL2_ONLY` makes the build fail if LGPL code is included (cited in openMVG's bundled-license notice, a secondary source) — [openMVG COPYRIGHT](https://portrait.gitee.com/IMMS_ROS/openMVG/blob/master/COPYRIGHT.md); discussion in [ceres-solver issue #1026](https://github.com/ceres-solver/ceres-solver/issues/1026)
- On SuiteSparse licensing, issue #1026 notes LGPL dependencies are generally not transitive when linked dynamically but may be when linked statically — [ceres issue #1026](https://github.com/ceres-solver/ceres-solver/issues/1026)

### Inferences
- **Useful no-ML modules** (prior knowledge): `core`, `imgproc` (filters, thresholding, contours, `cornerSubPix`), `features2d` (FAST/ORB/blob detector for markers), `video` (`calcOpticalFlowPyrLK` for point tracking, Kalman filter), `objdetect` (ArUco/ChArUco since 4.7, moved from contrib), and `calib`/`3d` in 5.x (`calibrateCamera`, `solvePnP`, `triangulatePoints`, `stereoCalibrate`). The `dnn` module can be excluded entirely, which satisfies the no-ML constraint.
- **Minimal build** (prior knowledge): `-DBUILD_LIST=core,imgproc,features2d,video,objdetect,calib3d` (4.x names; 5.x uses `3d,calib`), with `-DWITH_FFMPEG=OFF` so the app controls FFmpeg itself, `BUILD_opencv_dnn=OFF`, and `WITH_OPENCL=OFF` on mac. vcpkg's `opencv4` port exposes feature flags; OpenCV 5 port availability in vcpkg was not verified.
- **Version choice:** OpenCV 4.12/4.x is mature, and 5.0 is only about six months old. For calibration and PnP either works, but module names differ, so pin one version.
- **Ceres for bundle adjustment:** build with `EIGEN_MPL2_ONLY`, `SUITESPARSE=OFF` and `CXSPARSE=OFF` (or `EIGENSPARSE=ON`) to stay fully permissive (BSD + MPL2). Dense Schur or `SPARSE_SCHUR` with Eigen sparse is adequate for small multi-camera rigs. `miniglog` avoids a glog dependency.
- Eigen 3.4.x is the long-standing stable release (prior knowledge). It is header-only, and MPL2 is file-level copyleft that only applies if you modify Eigen files.

### Gaps
- Official per-module list and licence statement for OpenCV 5.0 and opencv_contrib 5.0 not obtained.
- Whether ArUco stays in main `objdetect` in 5.0: a NuGet description lists aruco among contrib extras, which conflicts with 4.7+ where it is in main. Unresolved.
- Current Ceres version (2.2 vs 2.3) not confirmed.

## Vulkan on macOS (MoltenVK vs KosmicKrisp, helper libraries, GPU vs CPU)

### Takeaway
The landscape changed in late 2026. LunarG's **KosmicKrisp** (Mesa-based, on Metal 4) is now Vulkan 1.4 conformant on Apple silicon, ships in the Vulkan SDK, and is Khronos's recommended path. MoltenVK and the Portability Initiative are being deprecated, though MoltenVK keeps working. KosmicKrisp needs **macOS 26+ and Apple silicon**, so on an M4 Pro both are usable. Write standard Vulkan 1.3 code and keep the portability-enumeration flag so MoltenVK still works.

### Cited Findings
- MoltenVK is a "layered implementation of Vulkan 1.4" on Metal. It supports `VK_KHR_portability_subset`. With the SDK loader on macOS, MoltenVK devices are returned only when `VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR` is set (requires `VK_KHR_portability_enumeration`) — [MoltenVK Runtime User Guide](https://github.com/KhronosGroup/MoltenVK/blob/main/Docs/MoltenVK_Runtime_UserGuide.md)
- MoltenVK limitations from that guide: no pipeline statistics queries, custom `VkAllocationCallbacks` are ignored, no `VK_POLYGON_MODE_POINT`, primitive restart is always on, and it loads no layers itself. SPIR-V is converted to MSL via SPIRV-Cross at `vkCreateShaderModule` time, and the pipeline cache can store converted MSL — [MoltenVK Runtime User Guide](https://github.com/KhronosGroup/MoltenVK/blob/main/Docs/MoltenVK_Runtime_UserGuide.md)
- MoltenVK 1.4.0 (Aug 2025) added Vulkan 1.4 support. A 1.4.2 RC raised minimums to macOS 12 / iOS 15 — [MoltenVK releases](https://github.com/KhronosGroup/MoltenVK/releases); [warp2search](https://www.warp2search.net/story/moltenvk-142rc1-lands-vulkan-14-support-for-apple-platforms/)
- Khronos news (2026-11-25): KosmicKrisp is "Vulkan 1.4 conformant on Apple silicon". Khronos is deprecating the Portability Initiative and removing its provisional extension from the spec — [Khronos news](https://www.khronos.org/news/permalink/from-portability-to-conformance-a-new-chapter-for-layered-vulkan-on-apple); blog: [Khronos blog](https://khronos.org/blog/from-portability-to-conformance-a-new-chapter-for-layered-vulkan-on-apple)
- Deprecation means KosmicKrisp is the recommended shipping path but MoltenVK does not stop working (search summary of the Khronos blog) — [Khronos blog](https://khronos.org/blog/from-portability-to-conformance-a-new-chapter-for-layered-vulkan-on-apple)
- KosmicKrisp passed Vulkan 1.3 CTS in Oct 2025 — [LunarG](https://www.lunarg.com/lunarg-achieves-vulkan-1-3-conformance-with-kosmickrisp-on-apple-silicon/); 1.4 conformance reported in 2026 — [Khronos](https://www.khronos.org/news/permalink/kosmickrisp-achieves-vulkan-1.4-conformance-on-apple-silicon); [Phoronix](https://www.phoronix.com/news/KosmicKrisp-Vulkan-1.4-2026). Date conflict: one GameDev.net summary gives Sept 2025 ([gamedev.net](https://gamedev.net/news/6019/)); the Khronos/Phoronix 2026 dating is more consistent.
- KosmicKrisp requires macOS 26+ (Metal 4) on Apple silicon. It has no iOS support yet, M1/M2 on macOS 26 have "considerably more issues", and experimental features sit behind `MESA_KK_EXPERIMENTAL` — [Mesa KosmicKrisp docs](https://docs.mesa3d.org/drivers/kosmickrisp.html)
- LunarG (Jan 2026) gives these recommendations:
  - Ship either or both drivers and select at runtime by OS or hardware.
  - Bundle a tested loader and drivers inside the app: ICD JSON manifests go in `Resources/vulkan/icd.d`, pointing to `libvulkan_kosmickrisp.dylib` / `libMoltenVK.dylib` in `Frameworks`.
  - Don't rely on a system-wide loader on macOS.
  - MoltenVK still covers Intel Macs and older macOS.
  — [LunarG, State of Vulkan on Apple Jan 2026](https://www.lunarg.com/?p=4048)
- The Vulkan SDK contains prebuilt MoltenVK and KosmicKrisp (e.g. SDK 1.4.335.0, Dec 2025) — [LunarG SDK 1.4.335.0](https://www.lunarg.com/?p=4002)
- VMA 3.3.0 (2025-05-12) is MIT licensed and added `vmaImportVulkanFunctionsFromVolk` for volk integration — [VMA changelog](https://ctan.csail.mit.edu/graphics/asymptote/VulkanMemoryAllocator/CHANGELOG.md); [GPUOpen VMA](https://gpuopen.com/vulkan-memory-allocator/)

### Inferences
- **Instance creation:** always enable `VK_KHR_portability_enumeration` and set the flag when the extension is available. When a device exposes `VK_KHR_portability_subset`, enable it and query `VkPhysicalDevicePortabilitySubsetFeaturesKHR`. Whether KosmicKrisp exposes the portability subset was not confirmed; being fully conformant it likely does not. Code that handles both is safest.
- **Target feature set:** Vulkan 1.3 core with dynamic rendering, synchronization2 and timeline semaphores. Avoid geometry shaders, tessellation-dependent designs, wide lines and point polygon mode; draw skeleton bones as instanced quads or cylinders and joints as instanced spheres. This makes the renderer behave the same on MoltenVK, KosmicKrisp, Windows and Linux.
- **Helper libraries** (prior knowledge, not re-verified this session):
  - [vk-bootstrap](https://github.com/charles-lunarg/vk-bootstrap) (MIT) handles instance, device and swapchain boilerplate and has portability-enumeration support.
  - [volk](https://github.com/zeux/volk) (MIT) is a meta-loader that avoids linking libvulkan and gives direct device function pointers.
  - [VMA](https://github.com/GPUOpen-LibrariesAndSDKs/VulkanMemoryAllocator) (MIT) handles memory allocation.
  - shaderc/glslc (Apache 2.0) compiles GLSL to SPIR-V offline at build time via a CMake custom command. Slang (Apache 2.0 with LLVM exception) is an alternative.
- **RAII:** Vulkan-Hpp's `vk::raii` (Apache 2.0 / MIT, ships with the SDK) or small custom `unique_handle<T, Deleter>` wrappers. Use per-frame deletion queues for resources still in flight.
- **GPU compute vs CPU SIMD at 1080p:** a 1080p frame is about 2 M pixels. Per-pixel ops such as colour conversion, thresholding, blur and gradients are memory-bound; on M4 Pro the CPU with NEON (via OpenCV's HAL/universal intrinsics) does these in about 1 ms per op per core. For an offline, accuracy-first pipeline, the CPU path is simpler and deterministic. GPU compute pays off when chaining many full-frame passes per frame, for real-time preview of filtered video, or when processing several camera streams at once. Even on unified memory, the CPU↔GPU sync and submit latency per frame (sub-millisecond to a few ms) erodes the gain for one or two cheap passes. Recommendation: CPU-first (OpenCV + Taskflow across frames), and keep Vulkan for preview rendering. Revisit GPU compute after profiling. These numbers are estimates and were not benchmarked.

### Gaps
- No primary benchmark source comparing Vulkan compute vs NEON for 1080p image ops on Apple silicon.
- KosmicKrisp licence (Mesa is mostly MIT) and its portability-subset behaviour were not confirmed from the Mesa page.
- The latest Vulkan SDK version as of Dec 2026 was not confirmed (1.4.335.0 is from Dec 2025; later SDKs bundled KosmicKrisp as core per Khronos, Sept 2026).

## UI: Dear ImGui + Vulkan/GLFW, ImGuizmo, ImPlot

### Takeaway
Dear ImGui (MIT) with the `imgui_impl_glfw` + `imgui_impl_vulkan` backends is the standard choice. Use the **docking** branch for a tool-style layout. The latest release seen is v1.93.1, and the Vulkan backend's descriptor model changed in 1.92.8. Add ImGuizmo (MIT) for 3D transform gizmos and ImPlot (MIT) for curve plots.

### Cited Findings
- Dear ImGui latest release v1.93.1 ("26 Nov"; year not shown on the page, likely 2026 from the release sequence) — [Dear ImGui releases](https://github.com/ocornut/imgui/releases)
- v1.92.8 redesigned `imgui_impl_vulkan` to use separate ImageView + Sampler instead of a combined image sampler. Custom descriptor pools need different minimum counts, and `ImGui_ImplVulkan_AddTexture()` no longer takes a sampler (a redirect keeps the old signature for now) — [Dear ImGui releases](https://github.com/ocornut/imgui/releases)

### Inferences
- (prior knowledge, not re-verified) The Vulkan backend supports dynamic rendering (`UseDynamicRendering` in init info), which suits a Vulkan 1.3 renderer. Render the 3D skeleton into an offscreen image and show it with `ImGui::Image` inside a docked viewport window, which gives easy picking and resizing.
- [ImGuizmo](https://github.com/CedricGuillemet/ImGuizmo) (MIT) provides translate/rotate/scale gizmos and a view cube for joint and camera editing. [ImPlot](https://github.com/epezent/implot) (MIT) suits plotting joint trajectories over time. ImPlot doesn't natively edit curves; drag points (`ImPlot::DragPoint`) or a custom widget is needed for keyframe editing. Both track ImGui versions, so pin compatible commits.
- GLFW (zlib) handles window/input and Vulkan surface creation on all three OSes. On macOS, GLFW needs `glfwCreateWindowSurface` with the bundled loader.
- ImGui multi-viewport on macOS with Vulkan has historically had rough edges; keep viewports disabled initially (prior knowledge).

### Gaps
- Exact year of v1.93.1 and docking-branch status were not confirmed. ImGuizmo/ImPlot current versions were not checked.

## Build and dependencies (CMake presets, vcpkg vs CPM vs Conan, sanitizers, clang-tidy)

### Takeaway
Use CMake ≥ 3.25 with `CMakePresets.json` and **vcpkg in manifest mode** for the heavy compiled dependencies (FFmpeg, OpenCV, Ceres), pinning a baseline. Use CPM.cmake or FetchContent only for small header-only libraries. Use Homebrew LLVM for fuzzing, because Apple clang lacks libFuzzer.

### Cited Findings
- Apple's Xcode clang does not include libFuzzer (`libclang_rt.fuzzer_osx.a` not found). The common fix is `brew install llvm` and pointing CC/CXX at it, with possible linker quirks such as duplicate `-lc++` warnings — [Stack Overflow mirror](https://kiwix.lema.org/stackoverflow.com_en_all_2023-11/questions/76115746/libclang-rt-fuzzer-osx-a-is-not-found-on-macos); [llvm-project issue #102630](https://github.com/llvm/llvm-project/issues/102630); [Core Lightning PR #8588](https://github.com/ElementsProject/lightning/pull/8588)

### Inferences
- (prior knowledge) vcpkg (MIT) builds FFmpeg/OpenCV/Ceres from source with per-feature control (e.g. `opencv4[core,...]`, `ffmpeg[avcodec,avformat,swscale]`) and custom triplets for dynamic FFmpeg plus static everything else. Binary caching keeps rebuilds fast. CPM.cmake is great for header-only libraries but painful for FFmpeg, which uses autotools. Conan 2 is capable but adds a Python toolchain; it is a reasonable second choice.
- Presets to define: `debug-asan` (`-fsanitize=address,undefined -fno-omit-frame-pointer`; Apple clang supports ASan/UBSan/TSan), `release`, `relwithdebinfo`, and `fuzz` (Homebrew clang). TSan is valuable given the threaded frame pipeline; it cannot be combined with ASan.
- clang-tidy: Apple clang does not ship clang-tidy; use Homebrew LLVM's. Enable `bugprone-*`, `performance-*`, `modernize-*` and `cppcoreguidelines-pro-type-member-init`. Set `CMAKE_EXPORT_COMPILE_COMMANDS=ON`.
- Run the Vulkan validation layers (bundled in the SDK) in debug presets. MoltenVK doesn't load layers itself, so the SDK loader is needed — see the [MoltenVK guide](https://github.com/KhronosGroup/MoltenVK/blob/main/Docs/MoltenVK_Runtime_UserGuide.md).

### Gaps
- No 2026 source compared vcpkg, CPM and Conan, and the current vcpkg OpenCV 5 / FFmpeg 8.1 port versions were not checked.

## Error handling and memory (std::expected, exceptions, RAII, arenas, mmap, corrupt input)

### Takeaway
`std::expected` is available in Apple's libc++ (Xcode 15+), so with Apple clang 21 use it directly in C++23 mode. tl::expected (CC0) is only needed for C++20-only toolchains. Use expected-based errors on I/O, decode and parse boundaries, and reserve exceptions/asserts for programmer errors.

### Cited Findings
- Apple's C++ support page lists `std::expected` (P0323R12) as requiring Xcode 15 or later — [Apple C++ language support](https://developer.apple.com/xcode/cpp)
- Monadic operations (`and_then`, `transform`, `or_else`; P2505R5) were implemented in libc++ in early 2023 — [libcxx-commits D140911](https://lists.llvm.org/pipermail/libcxx-commits/2023-January/048768.html)
- An LLVM bug titled "std::expected not available until clang 20" exists (context unclear, snippet only) — [llvm-bugs 108011](https://lists.llvm.org/pipermail/llvm-bugs/2024-September/122321.html). This is not a concern for Apple clang 21.

### Inferences
- Pattern: `enum class ErrorCode` + `struct Error { ErrorCode code; std::string context; }` and `template<class T> using Result = std::expected<T, Error>;`. Wrap FFmpeg's `AVERROR`, `VkResult` and file-I/O failures at the boundary. OpenCV and Ceres throw `cv::Exception`, so catch these at module boundaries and convert them. A desktop tool can also enable exceptions globally, since the dependencies use them; just keep the hot per-frame loop free of throw-for-control-flow.
- RAII: `std::unique_ptr` with custom deleters for `AVFormatContext` (`avformat_close_input`), `AVCodecContext` (`avcodec_free_context`), `AVFrame` and `AVPacket`; `vk::raii` or custom handles for Vulkan.
- Arena/linear allocators: a per-frame arena (reset each frame) for transient tracking data avoids malloc churn across worker threads. `std::pmr::monotonic_buffer_resource` is standard and sufficient; a custom bump allocator is optional. Note that MoltenVK ignores Vulkan `VkAllocationCallbacks` ([MoltenVK guide](https://github.com/KhronosGroup/MoltenVK/blob/main/Docs/MoltenVK_Runtime_UserGuide.md)).
- Memory-mapped I/O: `mmap` (POSIX) / `CreateFileMapping` (Windows) wrapped in a small RAII class, or [mio](https://github.com/vimpp/mio) (MIT, prior knowledge), for reading the custom binary format. Writing is simpler and safer as buffered sequential writes to a temp file followed by an atomic rename. Validate every offset and length read from a mapped file against the file size before dereferencing.

### Gaps
- No primary source consulted for mio or arena allocator libraries.

## Testing (GoogleTest vs Catch2 vs doctest, golden files, fuzzing)

### Takeaway
Any of the three frameworks works. GoogleTest (BSD-3) has the best CMake/CTest/IDE integration, and Catch2 v3 (BSL-1.0) has nicer syntax and built-in benchmarking. Add golden-file tests for the binary writer and a libFuzzer harness for the binary reader, built with Homebrew LLVM on macOS.

### Cited Findings
- libFuzzer is unavailable in Apple clang; Homebrew LLVM is required on macOS — [SO mirror](https://kiwix.lema.org/stackoverflow.com_en_all_2023-11/questions/76115746/libclang-rt-fuzzer-osx-a-is-not-found-on-macos); [LLVM libFuzzer docs](https://www.llvm.org/docs/_sources/LibFuzzer.rst.txt)

### Inferences
- Golden files: write a deterministic fixture (fixed skeleton, fixed timestamps) and compare it byte for byte with a checked-in `.bin`. Include a format version in the header, and add a "regenerate goldens" CMake target with diffs shown in hex. Also test round-trips (write → read → equal) and the reader rejecting truncated or bit-flipped files.
- Fuzz targets: `LLVMFuzzerTestOneInput` over the custom-format parser, combined with ASan/UBSan. Seed the corpus with golden files. Optionally fuzz the FFmpeg demux wrapper with small corrupt video samples, though FFmpeg itself is already fuzzed in OSS-Fuzz (prior knowledge). The same harness also runs on Linux CI with stock clang.
- (prior knowledge) doctest is the lightest and fastest to compile (MIT), but is less actively maintained than Catch2 v3 and GoogleTest.

### Gaps
- No current (2026) comparison or version check of the test frameworks was done.

## Threading (job system / task graph)

### Takeaway
Taskflow (MIT, header-only, C++17) suits per-frame pipeline graphs such as decode → preprocess → detect → track → solve, with pipelining across frames. enkiTS (zlib, C++11, compiled) suits a lighter, zero-allocation scheduler with priorities and pinning.

### Cited Findings
- Taskflow is MIT, header-only and needs C++17. It supports task graphs with conditional tasking, subflows and GPU offload — [Taskflow README (Debian copy)](https://sources.debian.org/src/taskflow/3.9.0%2Bds-1/README.md)
- enkiTS is zlib, C++11, and is compiled (`TaskScheduler.cpp`); it is designed for zero allocations during scheduling and supports priorities and thread pinning — [enkiTS repo](https://github.com/dougbinks/enkits)
- No independent head-to-head benchmark was found; claims come from each project's own docs.

### Inferences
- Structure: one decode thread (FFmpeg decode is sequential per stream; set `thread_count` and let libavcodec use its own threads), feeding a bounded ring buffer of frames into a Taskflow `tf::Pipeline` with parallel per-frame stages. Temporal tracking (optical flow between frame n and n+1) is a serial stage, and bundle adjustment runs as a whole-sequence or windowed job afterward. Ceres has its own threading (`num_threads`), so avoid oversubscription by giving it a dedicated phase. OpenCV also uses internal parallelism; `cv::setNumThreads(1)` inside worker tasks avoids nested oversubscription.
- The Vulkan render/UI thread stays separate and consumes immutable snapshots of results, e.g. via a triple buffer or `std::atomic<std::shared_ptr>`.

### Gaps
- Current Taskflow version (3.9.0 seen in Debian; newer likely exists) and enkiTS release were not confirmed.
