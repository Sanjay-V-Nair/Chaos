# Ceres Solver (BSD) with Eigen (MPL2 parts only) for the similarity solver (phase 4c). Owner approved both downloads
# on 2026-12-25. Fetched by tag, then checked against the pinned commit.
include(FetchContent)

function(chaos_check_commit name dir want)
  if(NOT EXISTS ${dir}/.git)
    return()  # a local copy given through FETCHCONTENT_SOURCE_DIR_*
  endif()
  execute_process(COMMAND git -C ${dir} rev-parse HEAD OUTPUT_VARIABLE got OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(NOT got STREQUAL want)
    message(FATAL_ERROR "${name} is at commit ${got}, expected ${want}")
  endif()
endfunction()

FetchContent_Declare(eigen
  GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
  GIT_TAG 3.4.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR do-not-build)  # headers only
FetchContent_MakeAvailable(eigen)
chaos_check_commit(Eigen ${eigen_SOURCE_DIR} 3147391d946bb4b6c68edd901f2add6ac1f31f8c)
add_library(Eigen3::Eigen INTERFACE IMPORTED GLOBAL)
target_include_directories(Eigen3::Eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})
target_compile_definitions(Eigen3::Eigen INTERFACE EIGEN_MPL2_ONLY)

# Ceres calls find_package(Eigen3): answer it with the target above.
set(_eigen_config ${CMAKE_BINARY_DIR}/eigen_config)
file(WRITE ${_eigen_config}/Eigen3Config.cmake
  "set(Eigen3_FOUND TRUE)\nset(Eigen3_VERSION 3.4.0)\nset(EIGEN3_INCLUDE_DIRS ${eigen_SOURCE_DIR})\n")
file(WRITE ${_eigen_config}/Eigen3ConfigVersion.cmake "set(PACKAGE_VERSION 3.4.0)\nset(PACKAGE_VERSION_COMPATIBLE TRUE)\n")
set(Eigen3_DIR ${_eigen_config} CACHE PATH "" FORCE)

foreach(_off GFLAGS SUITESPARSE ACCELERATESPARSE LAPACK EIGENMETIS USE_CUDA BUILD_TESTING BUILD_EXAMPLES BUILD_BENCHMARKS
        BUILD_SHARED_LIBS PROVIDE_UNINSTALL_TARGET)
  set(${_off} OFF CACHE BOOL "" FORCE)
endforeach()
set(MINIGLOG ON CACHE BOOL "" FORCE)
set(EIGENSPARSE ON CACHE BOOL "" FORCE)
set(MINIGLOG_MAX_LOG_LEVEL -2 CACHE STRING "" FORCE)  # errors only: Ceres logs to stderr

FetchContent_Declare(ceres
  GIT_REPOSITORY https://github.com/ceres-solver/ceres-solver.git
  GIT_TAG 2.2.0
  GIT_SHALLOW TRUE
  SYSTEM)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)  # Ceres 2.2 asks for an older CMake than CMake 4 accepts
FetchContent_MakeAvailable(ceres)
unset(CMAKE_POLICY_VERSION_MINIMUM)
chaos_check_commit(Ceres ${ceres_SOURCE_DIR} 85331393dc0dff09f6fb9903ab0c4bfa3e134b01)
# Eigen without optimisation is over ten times slower, so Ceres is optimised in the debug build too.
target_compile_options(ceres PRIVATE -O2 -w)
