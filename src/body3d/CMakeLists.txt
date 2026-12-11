add_library(chaos_body3d_vendor STATIC third_party/mhr_lbs.c)
target_include_directories(chaos_body3d_vendor PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

add_library(chaos_body3d STATIC gguf.cpp body_estimator.cpp)
target_include_directories(chaos_body3d PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_body3d PUBLIC chaos_pose2d_data PRIVATE chaos_body3d_vendor onnxruntime::onnxruntime)
target_compile_options(chaos_body3d PRIVATE -Wall -Wextra -Wpedantic)
