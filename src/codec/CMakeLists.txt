add_library(chaos_codec STATIC container_write.cpp container_read.cpp clip.cpp clip_v0.cpp quantize.cpp error_metric.cpp clip_codec.cpp)
target_include_directories(chaos_codec PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_codec PUBLIC chaos_core PRIVATE xxhash)
target_compile_options(chaos_codec PRIVATE -Wall -Wextra -Wpedantic)
