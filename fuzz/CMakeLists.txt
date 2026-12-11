add_executable(fuzz_container fuzz_container.cpp)
target_link_libraries(fuzz_container PRIVATE chaos_codec)
target_link_options(fuzz_container PRIVATE -fsanitize=fuzzer)

# DETS decoder without the ONNX-linked pose library.
add_executable(fuzz_detections fuzz_detections.cpp ${PROJECT_SOURCE_DIR}/src/pose2d/detections_io.cpp
                               ${PROJECT_SOURCE_DIR}/src/pose2d/pose_types.cpp)
target_include_directories(fuzz_detections PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(fuzz_detections PRIVATE chaos_codec chaos_core)
target_link_options(fuzz_detections PRIVATE -fsanitize=fuzzer)
