#pragma once

#include "app/orbit_camera.h"
#include "app/vk_context.h"
#include "core/error.h"
#include "core/math.h"

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace chaos {

struct LineVertex {
  float x, y, z;
  std::uint32_t rgba;  // R in the lowest byte (VK_FORMAT_R8G8B8A8_UNORM)
};

constexpr std::uint32_t rgba(std::uint8_t r, std::uint8_t g, std::uint8_t b) {
  return r | (g << 8) | (b << 16) | (0xFFu << 24);
}
inline constexpr std::uint32_t kLineGreen = rgba(80, 220, 120);
inline constexpr std::uint32_t kLineAmber = rgba(240, 180, 40);
inline constexpr std::uint32_t kLineRed = rgba(230, 60, 60);
inline constexpr std::uint32_t kLineGrid = rgba(70, 70, 80);
inline constexpr std::uint32_t kLineContact = rgba(60, 200, 230);  // planted foot

// Bone lines (child→parent, coloured by the child's confidence: green ≥ 0.5, amber > 0, red 0),
// then a 10×10 m ground grid at y = 0 with 1 m spacing.
std::vector<LineVertex> skeleton_lines(std::span<const Vec3> joints, std::span<const float> confidence,
                                       std::span<const std::int16_t> parents);

// Draws coloured lines into the swapchain image inside VkContext's dynamic rendering pass.
class SkeletonRenderer {
 public:
  static Result<std::unique_ptr<SkeletonRenderer>> create(const VkContext& vk, std::uint32_t max_vertices = 4096);
  ~SkeletonRenderer();  // waits for the device to go idle first
  SkeletonRenderer(const SkeletonRenderer&) = delete;
  SkeletonRenderer& operator=(const SkeletonRenderer&) = delete;

  // Both must be called from inside the RecordFn, where the current frame's buffer is no longer in use.
  // set_lines keeps the first max_vertices vertices.
  void set_lines(std::span<const LineVertex> vertices);
  void record(VkCommandBuffer cmd, VkExtent2D extent, const Mat4& view_proj);

 private:
  struct FrameBuffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    void* mapped = nullptr;
    std::uint32_t count = 0;
  };

  explicit SkeletonRenderer(const VkContext& vk) : vk_(vk) {}
  Result<void> create_pipeline();
  Result<void> create_buffers();

  const VkContext& vk_;
  std::uint32_t max_vertices_ = 0;
  VkPipelineLayout layout_ = VK_NULL_HANDLE;
  VkPipeline pipeline_ = VK_NULL_HANDLE;
  std::array<FrameBuffer, VkContext::kFramesInFlight> frames_{};
};

}  // namespace chaos
