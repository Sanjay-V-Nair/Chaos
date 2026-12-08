cmake_minimum_required(VERSION 3.28)
project(ChaosEngine LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(CHAOS_SANITIZE "Build with ASan + UBSan" OFF)
option(CHAOS_FUZZ "Build libFuzzer targets" OFF)
option(CHAOS_APP "Build the Vulkan app" ON)
option(CHAOS_TESTS "Build unit tests" ON)

if(CHAOS_FUZZ)
  # Instrument everything for coverage; only the fuzz target links the libFuzzer main.
  add_compile_options(-fsanitize=fuzzer-no-link)
endif()
if(CHAOS_SANITIZE)
  # -fno-sanitize-recover: any UB report aborts, so tests and the fuzzer fail on it.
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
endif()

include(cmake/Deps.cmake)

add_subdirectory(src/core)
add_subdirectory(src/codec)
add_subdirectory(src/command)
if(CHAOS_APP)
  add_subdirectory(src/app)
endif()

if(CHAOS_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
if(CHAOS_FUZZ)
  add_subdirectory(fuzz)
endif()
