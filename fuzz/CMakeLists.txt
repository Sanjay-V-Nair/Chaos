add_executable(fuzz_container fuzz_container.cpp)
target_link_libraries(fuzz_container PRIVATE chaos_codec)
target_link_options(fuzz_container PRIVATE -fsanitize=fuzzer)

# DETS decoder without the ONNX-linked pose library.
add_executable(fuzz_detections fuzz_detections.cpp ${PROJECT_SOURCE_DIR}/src/pose2d/detections_io.cpp
                               ${PROJECT_SOURCE_DIR}/src/pose2d/pose_types.cpp)
target_include_directories(fuzz_detections PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(fuzz_detections PRIVATE chaos_codec chaos_core)
target_link_options(fuzz_detections PRIVATE -fsanitize=fuzzer)

# Codec v1 payload decoders behind valid chunk hashes.
add_executable(fuzz_clip fuzz_clip.cpp)
target_link_libraries(fuzz_clip PRIVATE chaos_codec)
target_link_options(fuzz_clip PRIVATE -fsanitize=fuzzer)

# FBX importer (ufbx plus our bone extraction).
add_executable(fuzz_fbx fuzz_fbx.cpp)
target_link_libraries(fuzz_fbx PRIVATE chaos_rig_import)
target_link_options(fuzz_fbx PRIVATE -fsanitize=fuzzer)
