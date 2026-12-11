add_library(chaos_media STATIC video_decoder.cpp shot_cuts.cpp)
target_include_directories(chaos_media PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(chaos_media PUBLIC chaos_core PRIVATE ffmpeg::avformat ffmpeg::avcodec ffmpeg::swscale ffmpeg::avutil)
target_compile_options(chaos_media PRIVATE -Wall -Wextra -Wpedantic)
