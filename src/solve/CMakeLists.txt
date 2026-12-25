add_library(chaos_solve STATIC learned_lift.cpp skeleton.cpp kinematics.cpp filter.cpp rotations.cpp contacts.cpp foot_lock.cpp solve_clip.cpp observations.cpp camera.cpp score.cpp)
target_include_directories(chaos_solve PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_solve PUBLIC chaos_core chaos_pose2d_data)
target_compile_options(chaos_solve PRIVATE -Wall -Wextra -Wpedantic)
