# ACL (Animation Compression Library, MIT) and its RTM math submodule, header-only, for the codec bench only
# (spec §10.3: ACL is the size and error reference). Owner approved the download on 2026-12-11.
include(FetchContent)
FetchContent_Declare(acl
  GIT_REPOSITORY https://github.com/nfrechette/acl.git
  GIT_TAG v2.1.0
  GIT_SHALLOW TRUE
  GIT_SUBMODULES external/rtm
  SOURCE_SUBDIR do-not-build)  # headers only; skip ACL's own CMake
FetchContent_MakeAvailable(acl)
add_library(acl::acl INTERFACE IMPORTED GLOBAL)
target_include_directories(acl::acl SYSTEM INTERFACE ${acl_SOURCE_DIR}/includes ${acl_SOURCE_DIR}/external/rtm/includes)
