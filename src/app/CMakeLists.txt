find_program(GLSLC glslc REQUIRED HINTS $ENV{VULKAN_SDK}/bin)

# Shaders compile to SPIR-V as comma-separated uint32 words, #included into a C++ array.
set(_shader_dir ${CMAKE_CURRENT_BINARY_DIR}/shaders)
set(_shader_incs)
foreach(_s lines.vert lines.frag mesh.vert mesh.frag)
  set(_out ${_shader_dir}/${_s}.inc)
  add_custom_command(OUTPUT ${_out}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${_shader_dir}
    COMMAND ${GLSLC} --target-env=vulkan1.3 -O -mfmt=num -o ${_out} ${CMAKE_CURRENT_SOURCE_DIR}/shaders/${_s}
    DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/shaders/${_s}
    COMMENT "glslc ${_s}")
  list(APPEND _shader_incs ${_out})
endforeach()

add_library(chaos_app_lib STATIC vk_context.cpp imgui_layer.cpp orbit_camera.cpp skeleton_renderer.cpp image_file.cpp file_dialog.mm mesh_renderer.cpp
  ui/app_controller.cpp ui/panels.cpp ui/layout.cpp ui/score_strip.cpp ${_shader_incs})
target_include_directories(chaos_app_lib PRIVATE ${_shader_dir})
target_link_libraries(chaos_app_lib PUBLIC chaos_core chaos_project_analyze chaos_rig imgui glfw vk-bootstrap::vk-bootstrap Vulkan::Vulkan
  "-framework ImageIO" "-framework CoreGraphics" "-framework CoreFoundation" "-framework AppKit" "-framework UniformTypeIdentifiers")
set_source_files_properties(file_dialog.mm PROPERTIES COMPILE_OPTIONS -fobjc-arc)
target_compile_options(chaos_app_lib PRIVATE -Wall -Wextra -Wpedantic -Wno-missing-field-initializers)

add_executable(chaos_app main.cpp bake_cli.cpp)
target_link_libraries(chaos_app PRIVATE chaos_app_lib)
target_compile_definitions(chaos_app PRIVATE
  CHAOS_YOLOX_ONNX="${CHAOS_YOLOX_ONNX}"
  CHAOS_SAM3DB_DIR="${CHAOS_SAM3DB_DIR}"
  CHAOS_RTMPOSE_ONNX="${CHAOS_RTMPOSE_ONNX}")
target_compile_options(chaos_app PRIVATE -Wall -Wextra -Wpedantic -Wno-missing-field-initializers)
