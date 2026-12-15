#pragma once

// Draws the rig's skinned mesh (phase 4b): one textured, lit pipeline; positions and normals are skinned on the CPU
// and copied each frame, UVs and indices are uploaded once per mesh.

#include "app/image_file.h"
#include "app/orbit_camera.h"
#include "app/vk_context.h"
#include "core/error.h"
#include "core/math.h"
#include "rig/rig_mesh.h"

#include <array>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace chaos {

class MeshRenderer {
 public:
  static Result<std::unique_ptr<MeshRenderer>> create(const VkContext& vk, VkFormat color, VkFormat depth);
  ~MeshRenderer();  // waits for the device to go idle first
  MeshRenderer(const MeshRenderer&) = delete;
  MeshRenderer& operator=(const MeshRenderer&) = delete;

  // Replaces the mesh, one texture slot and one colour per material (a missing texture draws white × colour).
  // Waits for the device to go idle. An empty mesh draws nothing.
  Result<void> upload(const RigMesh& mesh, std::span<const std::shared_ptr<const RgbaImage>> textures, std::span<const Vec3> colors);

  // Inside the RecordFn. Ignored unless it has one entry per uploaded vertex.
  void set_pose(const SkinnedVertices& v);
  void record(VkCommandBuffer cmd, VkExtent2D extent, const Mat4& view_proj);

 private:
  struct Buffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    void* mapped = nullptr;
  };
  struct Texture {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkDescriptorSet set = VK_NULL_HANDLE;
  };

  explicit MeshRenderer(const VkContext& vk) : vk_(vk) {}
  Result<void> create_pipeline(VkFormat color, VkFormat depth);
  Result<Buffer> make_buffer(VkDeviceSize size, VkBufferUsageFlags usage, const void* data);
  Result<Texture> make_texture(const RgbaImage& image);
  void destroy_buffer(Buffer& b);
  void release_mesh();

  const VkContext& vk_;
  VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
  VkPipelineLayout layout_ = VK_NULL_HANDLE;
  VkPipeline pipeline_ = VK_NULL_HANDLE;
  VkSampler sampler_ = VK_NULL_HANDLE;
  VkCommandPool pool_ = VK_NULL_HANDLE;
  VkDescriptorPool descriptors_ = VK_NULL_HANDLE;

  Buffer indices_, uvs_;
  std::array<Buffer, VkContext::kFramesInFlight> positions_{}, normals_{};
  std::vector<Texture> textures_;  // per material
  std::vector<Vec3> colors_;
  std::vector<MeshPart> parts_;
  std::size_t vertices_ = 0;
  std::array<bool, VkContext::kFramesInFlight> posed_{};
};

}  // namespace chaos
