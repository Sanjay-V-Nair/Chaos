# Import needs only core and codec, so the fuzz build (no media) can fuzz it.
add_library(chaos_rig_import STATIC rig.cpp fbx_import.cpp rig_mesh.cpp texture_find.cpp)
target_include_directories(chaos_rig_import PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_rig_import PUBLIC chaos_codec chaos_core PRIVATE ufbx)
target_compile_options(chaos_rig_import PRIVATE -Wall -Wextra -Wpedantic)

# Mapping and retargeting use the canonical skeleton from solve (media builds only).
if(CHAOS_MEDIA)
  add_library(chaos_rig STATIC hungarian.cpp bone_map.cpp retarget.cpp)
  target_link_libraries(chaos_rig PUBLIC chaos_rig_import chaos_solve)
  target_compile_options(chaos_rig PRIVATE -Wall -Wextra -Wpedantic)
endif()
