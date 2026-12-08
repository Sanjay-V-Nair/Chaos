#pragma once

#include "app/vk_context.h"

namespace chaos {

// Owns Dear ImGui's context and its GLFW + Vulkan backends.
class ImGuiLayer {
 public:
  static Result<std::unique_ptr<ImGuiLayer>> create(GLFWwindow* window, const VkContext& vk);
  ~ImGuiLayer();
  ImGuiLayer(const ImGuiLayer&) = delete;
  ImGuiLayer& operator=(const ImGuiLayer&) = delete;

  void begin_frame();               // call before any ImGui:: widget calls
  void end_frame();                 // call every frame after the widgets, even if nothing is drawn
  void record(VkCommandBuffer cmd);  // call inside VkContext::draw_frame's record callback

 private:
  ImGuiLayer() = default;
  VkDevice device_ = VK_NULL_HANDLE;  // waited on before backend shutdown
  bool glfw_ready_ = false;
  bool vulkan_ready_ = false;
};

}  // namespace chaos
