include(Catch)
add_executable(chaos_tests
  core/test_error.cpp
  core/test_file_io.cpp
  codec/test_container_write.cpp
  codec/test_container_read.cpp
  command/test_command_stack.cpp)
target_link_libraries(chaos_tests PRIVATE chaos_core chaos_codec chaos_command xxhash Catch2::Catch2WithMain)
target_compile_definitions(chaos_tests PRIVATE CHAOS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/codec")
catch_discover_tests(chaos_tests)

if(TARGET chaos_app)
  # Headless GPU probe: passes only if a Vulkan 1.3 device was created.
  add_test(NAME probe COMMAND chaos_app --probe)
  set_tests_properties(probe PROPERTIES PASS_REGULAR_EXPRESSION "device: .+")
endif()
