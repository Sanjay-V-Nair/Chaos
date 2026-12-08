add_library(chaos_command STATIC command_stack.cpp)
target_include_directories(chaos_command PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_command PUBLIC chaos_core)
target_compile_options(chaos_command PRIVATE -Wall -Wextra -Wpedantic)
