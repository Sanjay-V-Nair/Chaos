# ufbx (MIT): single-file FBX reader, pinned. Built as a small static library.
FetchContent_Declare(ufbx
  GIT_REPOSITORY https://github.com/ufbx/ufbx.git
  GIT_TAG v0.24.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR do-not-build)
FetchContent_MakeAvailable(ufbx)
add_library(ufbx STATIC ${ufbx_SOURCE_DIR}/ufbx.c)
target_include_directories(ufbx SYSTEM PUBLIC ${ufbx_SOURCE_DIR})
set_target_properties(ufbx PROPERTIES C_STANDARD 99)
# ufbx's f64→i64 clamp compares against (double)INT64_MAX, which rounds up to 2^63, so 2^63 itself overflows the
# cast (fuzz_fbx finding). The hardware saturates it on arm64; keep UBSan's check off for this one vendored file.
target_compile_options(ufbx PRIVATE -fno-sanitize=float-cast-overflow)
