add_executable(chaos_app main.cpp vk_context.cpp imgui_layer.cpp)
target_link_libraries(chaos_app PRIVATE chaos_core imgui glfw vk-bootstrap::vk-bootstrap Vulkan::Vulkan)
target_compile_options(chaos_app PRIVATE -Wall -Wextra -Wpedantic -Wno-missing-field-initializers)
