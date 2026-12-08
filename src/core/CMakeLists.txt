add_library(chaos_core STATIC log.cpp error.cpp file_io.cpp)
target_include_directories(chaos_core PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_compile_options(chaos_core PRIVATE -Wall -Wextra -Wpedantic)
