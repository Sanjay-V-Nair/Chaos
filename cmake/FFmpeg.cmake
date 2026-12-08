# FFmpeg n8.1.3 built from source, LGPL only (never --enable-gpl / --enable-nonfree),
# as shared libraries. Built once per build tree; takes a few minutes.
include(ExternalProject)
include(ProcessorCount)
ProcessorCount(CHAOS_NPROC)

set(FFMPEG_PREFIX ${CMAKE_BINARY_DIR}/_deps/ffmpeg-install)
file(MAKE_DIRECTORY ${FFMPEG_PREFIX}/include)

set(FFMPEG_LIBS avformat avcodec swscale avutil)
set(FFMPEG_BYPRODUCTS)
foreach(lib ${FFMPEG_LIBS})
  list(APPEND FFMPEG_BYPRODUCTS ${FFMPEG_PREFIX}/lib/lib${lib}${CMAKE_SHARED_LIBRARY_SUFFIX})
endforeach()

ExternalProject_Add(ffmpeg_ep
  GIT_REPOSITORY https://github.com/FFmpeg/FFmpeg.git
  GIT_TAG n8.1.3
  GIT_SHALLOW TRUE
  PREFIX ${CMAKE_BINARY_DIR}/_deps/ffmpeg
  UPDATE_COMMAND ""
  CONFIGURE_COMMAND <SOURCE_DIR>/configure
    --prefix=${FFMPEG_PREFIX}
    --cc=${CMAKE_C_COMPILER}
    --enable-shared --disable-static
    --disable-programs --disable-doc --disable-network
    --enable-videotoolbox --enable-pic
  BUILD_COMMAND make -j${CHAOS_NPROC}
  INSTALL_COMMAND make install
  BUILD_BYPRODUCTS ${FFMPEG_BYPRODUCTS})

foreach(lib ${FFMPEG_LIBS})
  add_library(ffmpeg::${lib} SHARED IMPORTED GLOBAL)
  set_target_properties(ffmpeg::${lib} PROPERTIES
    IMPORTED_LOCATION ${FFMPEG_PREFIX}/lib/lib${lib}${CMAKE_SHARED_LIBRARY_SUFFIX}
    INTERFACE_INCLUDE_DIRECTORIES ${FFMPEG_PREFIX}/include)
  # INTERFACE_SYSTEM: FFmpeg headers are not ours to warn about.
  set_property(TARGET ffmpeg::${lib} PROPERTY INTERFACE_SYSTEM_INCLUDE_DIRECTORIES ${FFMPEG_PREFIX}/include)
  add_dependencies(ffmpeg::${lib} ffmpeg_ep)
endforeach()
