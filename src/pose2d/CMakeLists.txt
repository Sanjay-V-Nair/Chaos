# Data only (no ONNX Runtime): types, detection cache, tracking. solve/project link this.
add_library(chaos_pose2d_data STATIC pose_types.cpp detections_io.cpp subject_track.cpp)
target_include_directories(chaos_pose2d_data PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_pose2d_data PUBLIC chaos_core chaos_codec)
target_compile_options(chaos_pose2d_data PRIVATE -Wall -Wextra -Wpedantic)

# Inference.
add_library(chaos_pose2d STATIC preprocess.cpp pose_estimator.cpp)
target_include_directories(chaos_pose2d PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_pose2d PUBLIC chaos_pose2d_data PRIVATE onnxruntime::onnxruntime)
target_compile_options(chaos_pose2d PRIVATE -Wall -Wextra -Wpedantic)
