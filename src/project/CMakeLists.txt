add_library(chaos_project STATIC session.cpp project.cpp)
target_include_directories(chaos_project PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_project PUBLIC chaos_core chaos_command chaos_pose2d_data chaos_rig)
target_compile_options(chaos_project PRIVATE -Wall -Wextra -Wpedantic)

# Analysis and bake: pulls in decoding, inference, lift and the codec.
add_library(chaos_project_analyze STATIC analyze.cpp score_session.cpp tune.cpp)
target_include_directories(chaos_project_analyze PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_project_analyze PUBLIC chaos_project chaos_media chaos_pose2d chaos_body3d chaos_solve chaos_codec)
target_compile_options(chaos_project_analyze PRIVATE -Wall -Wextra -Wpedantic)
