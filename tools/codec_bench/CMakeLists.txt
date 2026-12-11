add_library(chaos_bvh STATIC bvh.cpp asf_amc.cpp)
target_include_directories(chaos_bvh PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(chaos_bvh PUBLIC chaos_codec chaos_core)

if(CHAOS_CODEC_BENCH AND CHAOS_MEDIA)
  add_executable(chaos_codec_bench main.cpp)
  target_link_libraries(chaos_codec_bench PRIVATE chaos_bvh chaos_project_analyze acl::acl)
endif()
