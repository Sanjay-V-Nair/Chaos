# Import needs only core and codec, so the fuzz build (no media) can fuzz it.
add_library(chaos_rig_import STATIC rig.cpp fbx_import.cpp)
target_include_directories(chaos_rig_import PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_rig_import PUBLIC chaos_codec chaos_core PRIVATE ufbx)
target_compile_options(chaos_rig_import PRIVATE -Wall -Wextra -Wpedantic)
