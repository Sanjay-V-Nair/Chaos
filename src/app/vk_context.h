#pragma once

#include "core/error.h"

#include <vulkan/vulkan.h>
#include <VkBootstrap.h>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

struct GLFWwindow;

namespace chaos {

struct GpuInfo {
  std::string device_name;
  std::string driver_name;
  std::uint32_t api_version;
};

// Records draw commands into the frame's command buffer, inside dynamic rendering.
using RecordFn = std::function<void(VkCommandBuffer)>;

// Owns the Vulkan instance, device, swapchain and per-frame sync objects.
class VkContext {
 public:
  // window == nullptr creates a headless context (no surface, no swapchain).
  static Result<std::unique_ptr<VkContext>> create(GLFWwindow* window);
  ~VkContext();
  VkContext(const VkContext&) = delete;
  VkContext& operator=(const VkContext&) = delete;

  GpuInfo info() const;

  // Acquire, clear, record, present. Recreates the swapchain when it is out of
  // date or the window was resized; skips the frame while minimized.
  // An error leaves the context unusable: destroy it.
  Result<void> draw_frame(const RecordFn& record);

  // Read by the ImGui layer.
  VkInstance instance() const { return instance_.instance; }
  VkPhysicalDevice physical_device() const { return device_.physical_device.physical_device; }
  VkDevice device() const { return device_.device; }
  VkQueue queue() const { return queue_; }
  std::uint32_t queue_family() const { return queue_family_; }
  VkFormat swapchain_format() const { return swapchain_.image_format; }
  std::uint32_t image_count() const { return swapchain_.image_count; }
  VkExtent2D extent() const { return swapchain_.extent; }
  // Depth attachment of the frame's rendering pass, cleared to 1 each frame; pipelines drawn in it declare it.
  static constexpr VkFormat kDepthFormat = VK_FORMAT_D32_SFLOAT;
  VkFormat depth_format() const { return kDepthFormat; }

  static constexpr std::uint32_t kFramesInFlight = 2;
  // The frame being recorded. Its fence has been waited on once draw_frame calls the RecordFn,
  // so per-frame resources indexed by it are free to overwrite from inside the RecordFn.
  std::uint32_t frame_index() const { return frame_index_; }

 private:

  struct Frame {
    VkCommandPool pool = VK_NULL_HANDLE;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    VkFence in_flight = VK_NULL_HANDLE;
    VkSemaphore image_ready = VK_NULL_HANDLE;
  };

  VkContext() = default;
  Result<void> create_frames();
  Result<void> create_swapchain();
  Result<void> create_depth();
  void destroy_swapchain_views();
  Result<bool> recreate_swapchain();  // false = window minimized, frame skipped
  Result<void> record_and_submit(Frame& frame, std::uint32_t image, const RecordFn& record);

  GLFWwindow* window_ = nullptr;
  vkb::Instance instance_;
  VkSurfaceKHR surface_ = VK_NULL_HANDLE;
  vkb::Device device_;
  VkQueue queue_ = VK_NULL_HANDLE;
  std::uint32_t queue_family_ = 0;
  vkb::Swapchain swapchain_;
  std::vector<VkImage> images_;
  std::vector<VkImageView> views_;
  std::vector<VkSemaphore> render_done_;  // one per swapchain image
  VkImage depth_image_ = VK_NULL_HANDLE;   // swapchain-sized, recreated with it
  VkDeviceMemory depth_memory_ = VK_NULL_HANDLE;
  VkImageView depth_view_ = VK_NULL_HANDLE;
  std::array<Frame, kFramesInFlight> frames_{};
  std::uint32_t frame_index_ = 0;
  bool needs_recreate_ = false;
};

}  // namespace chaos
