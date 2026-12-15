#include "app/mesh_renderer.h"

#include <cstring>
#include <string>

namespace chaos {
namespace {

constexpr std::uint32_t kVertSpv[] = {
#include "mesh.vert.inc"
};
constexpr std::uint32_t kFragSpv[] = {
#include "mesh.frag.inc"
};

struct Push {
  Mat4 view_proj;
  std::array<float, 4> color;
};

std::unexpected<Error> vk_fail(const char* what, VkResult r) {
  return std::unexpected(make_error(Errc::vulkan, std::string(what) + " failed: VkResult " + std::to_string(r)));
}

Result<VkShaderModule> make_module(VkDevice device, std::span<const std::uint32_t> words) {
  VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  info.codeSize = words.size_bytes();
  info.pCode = words.data();
  VkShaderModule m = VK_NULL_HANDLE;
  if (VkResult r = vkCreateShaderModule(device, &info, nullptr, &m); r != VK_SUCCESS) return vk_fail("create shader module", r);
  return m;
}

Result<std::uint32_t> memory_type(VkPhysicalDevice gpu, std::uint32_t bits, VkMemoryPropertyFlags wanted) {
  VkPhysicalDeviceMemoryProperties props{};
  vkGetPhysicalDeviceMemoryProperties(gpu, &props);
  for (std::uint32_t i = 0; i < props.memoryTypeCount; ++i)
    if ((bits & (1u << i)) && (props.memoryTypes[i].propertyFlags & wanted) == wanted) return i;
  return std::unexpected(make_error(Errc::vulkan, "no suitable memory type for the mesh"));
}

const RgbaImage kWhite{1, 1, {255, 255, 255, 255}};

}  // namespace

Result<std::unique_ptr<MeshRenderer>> MeshRenderer::create(const VkContext& vk, VkFormat color, VkFormat depth) {
  std::unique_ptr<MeshRenderer> r(new MeshRenderer(vk));
  VkDevice device = vk.device();
  VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
  pool.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
  pool.queueFamilyIndex = vk.queue_family();
  if (VkResult e = vkCreateCommandPool(device, &pool, nullptr, &r->pool_); e != VK_SUCCESS) return vk_fail("create mesh command pool", e);
  VkSamplerCreateInfo s{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
  s.magFilter = s.minFilter = VK_FILTER_LINEAR;
  s.addressModeU = s.addressModeV = s.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
  s.maxLod = 0;
  if (VkResult e = vkCreateSampler(device, &s, nullptr, &r->sampler_); e != VK_SUCCESS) return vk_fail("create sampler", e);
  if (auto p = r->create_pipeline(color, depth); !p) return std::unexpected(p.error());
  return r;
}

MeshRenderer::~MeshRenderer() {
  VkDevice device = vk_.device();
  vkDeviceWaitIdle(device);
  release_mesh();
  vkDestroyPipeline(device, pipeline_, nullptr);
  vkDestroyPipelineLayout(device, layout_, nullptr);
  vkDestroyDescriptorSetLayout(device, set_layout_, nullptr);
  vkDestroySampler(device, sampler_, nullptr);
  vkDestroyCommandPool(device, pool_, nullptr);
}

Result<void> MeshRenderer::create_pipeline(VkFormat color, VkFormat depth_format) {
  VkDevice device = vk_.device();
  VkDescriptorSetLayoutBinding binding{0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
  VkDescriptorSetLayoutCreateInfo set_info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  set_info.bindingCount = 1;
  set_info.pBindings = &binding;
  if (VkResult r = vkCreateDescriptorSetLayout(device, &set_info, nullptr, &set_layout_); r != VK_SUCCESS)
    return vk_fail("create descriptor set layout", r);
  VkPushConstantRange push{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(Push)};
  VkPipelineLayoutCreateInfo layout_info{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  layout_info.setLayoutCount = 1;
  layout_info.pSetLayouts = &set_layout_;
  layout_info.pushConstantRangeCount = 1;
  layout_info.pPushConstantRanges = &push;
  if (VkResult r = vkCreatePipelineLayout(device, &layout_info, nullptr, &layout_); r != VK_SUCCESS)
    return vk_fail("create mesh pipeline layout", r);

  auto vert = make_module(device, kVertSpv);
  if (!vert) return std::unexpected(vert.error());
  auto frag = make_module(device, kFragSpv);
  if (!frag) {
    vkDestroyShaderModule(device, *vert, nullptr);
    return std::unexpected(frag.error());
  }
  VkPipelineShaderStageCreateInfo stages[2]{};
  stages[0] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_VERTEX_BIT, *vert, "main", nullptr};
  stages[1] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_FRAGMENT_BIT, *frag, "main", nullptr};

  // Separate streams: positions and normals change every frame, UVs never.
  const VkVertexInputBindingDescription bindings[3]{{0, sizeof(Vec3), VK_VERTEX_INPUT_RATE_VERTEX},
                                                    {1, sizeof(Vec3), VK_VERTEX_INPUT_RATE_VERTEX},
                                                    {2, sizeof(float) * 2, VK_VERTEX_INPUT_RATE_VERTEX}};
  const VkVertexInputAttributeDescription attrs[3]{{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                                                   {1, 1, VK_FORMAT_R32G32B32_SFLOAT, 0},
                                                   {2, 2, VK_FORMAT_R32G32_SFLOAT, 0}};
  VkPipelineVertexInputStateCreateInfo vertex_input{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
  vertex_input.vertexBindingDescriptionCount = 3;
  vertex_input.pVertexBindingDescriptions = bindings;
  vertex_input.vertexAttributeDescriptionCount = 3;
  vertex_input.pVertexAttributeDescriptions = attrs;
  VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
  assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
  VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
  viewport.viewportCount = 1;
  viewport.scissorCount = 1;
  VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
  raster.polygonMode = VK_POLYGON_MODE_FILL;
  raster.cullMode = VK_CULL_MODE_NONE;  // FBX winding and single-sided cloth vary
  raster.lineWidth = 1.f;
  VkPipelineMultisampleStateCreateInfo multisample{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
  multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
  VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
  depth.depthTestEnable = VK_TRUE;
  depth.depthWriteEnable = VK_TRUE;
  depth.depthCompareOp = VK_COMPARE_OP_LESS;
  VkPipelineColorBlendAttachmentState blend_attachment{};
  blend_attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
  VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
  blend.attachmentCount = 1;
  blend.pAttachments = &blend_attachment;
  VkDynamicState dyn_states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
  VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
  dynamic.dynamicStateCount = 2;
  dynamic.pDynamicStates = dyn_states;
  VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
  rendering.colorAttachmentCount = 1;
  rendering.pColorAttachmentFormats = &color;
  rendering.depthAttachmentFormat = depth_format;

  VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
  info.pNext = &rendering;
  info.stageCount = 2;
  info.pStages = stages;
  info.pVertexInputState = &vertex_input;
  info.pInputAssemblyState = &assembly;
  info.pViewportState = &viewport;
  info.pRasterizationState = &raster;
  info.pMultisampleState = &multisample;
  info.pDepthStencilState = &depth;
  info.pColorBlendState = &blend;
  info.pDynamicState = &dynamic;
  info.layout = layout_;
  VkResult r = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &pipeline_);
  vkDestroyShaderModule(device, *vert, nullptr);
  vkDestroyShaderModule(device, *frag, nullptr);
  if (r != VK_SUCCESS) return vk_fail("create mesh pipeline", r);
  return {};
}

// shortcut: host-visible buffers with one vkAllocateMemory each; move to VMA and device-local memory if the
// mesh ever becomes a bottleneck.
Result<MeshRenderer::Buffer> MeshRenderer::make_buffer(VkDeviceSize size, VkBufferUsageFlags usage, const void* data) {
  VkDevice device = vk_.device();
  Buffer b;
  VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
  info.size = std::max<VkDeviceSize>(size, 4);
  info.usage = usage;
  info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
  if (VkResult r = vkCreateBuffer(device, &info, nullptr, &b.buffer); r != VK_SUCCESS) return vk_fail("create mesh buffer", r);
  VkMemoryRequirements req{};
  vkGetBufferMemoryRequirements(device, b.buffer, &req);
  auto type = memory_type(vk_.physical_device(), req.memoryTypeBits,
                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
  if (!type) {
    destroy_buffer(b);
    return std::unexpected(type.error());
  }
  VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  alloc.allocationSize = req.size;
  alloc.memoryTypeIndex = *type;
  VkResult r = vkAllocateMemory(device, &alloc, nullptr, &b.memory);
  if (r == VK_SUCCESS) r = vkBindBufferMemory(device, b.buffer, b.memory, 0);
  if (r == VK_SUCCESS) r = vkMapMemory(device, b.memory, 0, VK_WHOLE_SIZE, 0, &b.mapped);
  if (r != VK_SUCCESS) {
    destroy_buffer(b);
    return vk_fail("allocate mesh buffer", r);
  }
  if (data && size > 0) std::memcpy(b.mapped, data, size);
  return b;
}

void MeshRenderer::destroy_buffer(Buffer& b) {
  VkDevice device = vk_.device();
  if (b.buffer) vkDestroyBuffer(device, b.buffer, nullptr);
  if (b.memory) vkFreeMemory(device, b.memory, nullptr);
  b = {};
}

Result<MeshRenderer::Texture> MeshRenderer::make_texture(const RgbaImage& image) {
  VkDevice device = vk_.device();
  Texture t;
  const auto fail = [&](const char* what, VkResult r) {
    if (t.view) vkDestroyImageView(device, t.view, nullptr);
    if (t.image) vkDestroyImage(device, t.image, nullptr);
    if (t.memory) vkFreeMemory(device, t.memory, nullptr);
    return vk_fail(what, r);
  };
  VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  info.imageType = VK_IMAGE_TYPE_2D;
  info.format = VK_FORMAT_R8G8B8A8_UNORM;  // the swapchain is UNORM too: colours pass through unchanged
  info.extent = {static_cast<std::uint32_t>(image.width), static_cast<std::uint32_t>(image.height), 1};
  info.mipLevels = 1;
  info.arrayLayers = 1;
  info.samples = VK_SAMPLE_COUNT_1_BIT;
  info.tiling = VK_IMAGE_TILING_OPTIMAL;
  info.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
  if (VkResult r = vkCreateImage(device, &info, nullptr, &t.image); r != VK_SUCCESS) return fail("create texture", r);
  VkMemoryRequirements req{};
  vkGetImageMemoryRequirements(device, t.image, &req);
  auto type = memory_type(vk_.physical_device(), req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
  if (!type) return fail("texture memory type", VK_ERROR_OUT_OF_DEVICE_MEMORY);
  VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  alloc.allocationSize = req.size;
  alloc.memoryTypeIndex = *type;
  if (VkResult r = vkAllocateMemory(device, &alloc, nullptr, &t.memory); r != VK_SUCCESS) return fail("allocate texture", r);
  if (VkResult r = vkBindImageMemory(device, t.image, t.memory, 0); r != VK_SUCCESS) return fail("bind texture", r);

  auto staging = make_buffer(image.rgba.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, image.rgba.data());
  if (!staging) return fail("texture staging", VK_ERROR_OUT_OF_HOST_MEMORY);
  VkCommandBufferAllocateInfo cmd_info{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
  cmd_info.commandPool = pool_;
  cmd_info.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  cmd_info.commandBufferCount = 1;
  VkCommandBuffer cmd = VK_NULL_HANDLE;
  VkResult r = vkAllocateCommandBuffers(device, &cmd_info, &cmd);
  if (r == VK_SUCCESS) {
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &begin);
    VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    barrier.srcStageMask = VK_PIPELINE_STAGE_2_NONE;
    barrier.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    barrier.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    barrier.image = t.image;
    barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dep.imageMemoryBarrierCount = 1;
    dep.pImageMemoryBarriers = &barrier;
    vkCmdPipelineBarrier2(cmd, &dep);
    VkBufferImageCopy copy{};
    copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    copy.imageExtent = info.extent;
    vkCmdCopyBufferToImage(cmd, staging->buffer, t.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
    barrier.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    barrier.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
    barrier.dstAccessMask = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    vkCmdPipelineBarrier2(cmd, &dep);
    r = vkEndCommandBuffer(cmd);
  }
  if (r == VK_SUCCESS) {
    VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &cmd;
    r = vkQueueSubmit(vk_.queue(), 1, &submit, VK_NULL_HANDLE);
    if (r == VK_SUCCESS) r = vkQueueWaitIdle(vk_.queue());
  }
  if (cmd) vkFreeCommandBuffers(device, pool_, 1, &cmd);
  destroy_buffer(*staging);
  if (r != VK_SUCCESS) return fail("upload texture", r);

  VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
  view.image = t.image;
  view.viewType = VK_IMAGE_VIEW_TYPE_2D;
  view.format = info.format;
  view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  if (VkResult e = vkCreateImageView(device, &view, nullptr, &t.view); e != VK_SUCCESS) return fail("create texture view", e);
  return t;
}

void MeshRenderer::release_mesh() {
  VkDevice device = vk_.device();
  for (Texture& t : textures_) {
    if (t.view) vkDestroyImageView(device, t.view, nullptr);
    if (t.image) vkDestroyImage(device, t.image, nullptr);
    if (t.memory) vkFreeMemory(device, t.memory, nullptr);
  }
  textures_.clear();
  if (descriptors_) vkDestroyDescriptorPool(device, descriptors_, nullptr);
  descriptors_ = VK_NULL_HANDLE;
  destroy_buffer(indices_);
  destroy_buffer(uvs_);
  for (auto& b : positions_) destroy_buffer(b);
  for (auto& b : normals_) destroy_buffer(b);
  parts_.clear();
  colors_.clear();
  vertices_ = 0;
  posed_.fill(false);
}

Result<void> MeshRenderer::upload(const RigMesh& mesh, std::span<const std::shared_ptr<const RgbaImage>> textures,
                                  std::span<const Vec3> colors) {
  if (textures.size() != mesh.materials.size() || colors.size() != mesh.materials.size())
    return std::unexpected(make_error(Errc::invalid_argument, "mesh upload: one texture slot and one colour per material"));
  vkDeviceWaitIdle(vk_.device());
  release_mesh();
  if (mesh.indices.empty()) return {};

  const auto fail = [&](const Error& e) {
    release_mesh();
    return std::unexpected(e);
  };
  const std::size_t n = mesh.positions.size();
  auto ib = make_buffer(mesh.indices.size() * sizeof(std::uint32_t), VK_BUFFER_USAGE_INDEX_BUFFER_BIT, mesh.indices.data());
  if (!ib) return fail(ib.error());
  indices_ = *ib;
  auto ub = make_buffer(n * sizeof(float) * 2, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, mesh.uvs.data());
  if (!ub) return fail(ub.error());
  uvs_ = *ub;
  for (std::size_t f = 0; f < positions_.size(); ++f) {
    auto p = make_buffer(n * sizeof(Vec3), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, mesh.positions.data());
    if (!p) return fail(p.error());
    positions_[f] = *p;
    auto nb = make_buffer(n * sizeof(Vec3), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, mesh.normals.data());
    if (!nb) return fail(nb.error());
    normals_[f] = *nb;
  }

  const auto count = static_cast<std::uint32_t>(mesh.materials.size());
  VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, count};
  VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = count;
  pool.poolSizeCount = 1;
  pool.pPoolSizes = &size;
  if (VkResult r = vkCreateDescriptorPool(vk_.device(), &pool, nullptr, &descriptors_); r != VK_SUCCESS)
    return fail(vk_fail("create descriptor pool", r).error());
  for (std::size_t m = 0; m < mesh.materials.size(); ++m) {
    auto t = make_texture(textures[m] ? *textures[m] : kWhite);
    if (!t) return fail(t.error());
    VkDescriptorSetAllocateInfo alloc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    alloc.descriptorPool = descriptors_;
    alloc.descriptorSetCount = 1;
    alloc.pSetLayouts = &set_layout_;
    if (VkResult r = vkAllocateDescriptorSets(vk_.device(), &alloc, &t->set); r != VK_SUCCESS) {
      textures_.push_back(*t);
      return fail(vk_fail("allocate descriptor set", r).error());
    }
    VkDescriptorImageInfo image{sampler_, t->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = t->set;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = &image;
    vkUpdateDescriptorSets(vk_.device(), 1, &write, 0, nullptr);
    textures_.push_back(*t);
  }
  colors_.assign(colors.begin(), colors.end());
  parts_ = mesh.parts;
  vertices_ = n;
  posed_.fill(true);  // buffers start in bind pose
  return {};
}

void MeshRenderer::set_pose(const SkinnedVertices& v) {
  const std::uint32_t f = vk_.frame_index();
  if (vertices_ == 0 || v.positions.size() != vertices_ || v.normals.size() != vertices_) return;
  std::memcpy(positions_[f].mapped, v.positions.data(), vertices_ * sizeof(Vec3));
  std::memcpy(normals_[f].mapped, v.normals.data(), vertices_ * sizeof(Vec3));
  posed_[f] = true;
}

void MeshRenderer::record(VkCommandBuffer cmd, VkExtent2D extent, const Mat4& view_proj) {
  const std::uint32_t f = vk_.frame_index();
  if (vertices_ == 0 || !posed_[f] || extent.width == 0 || extent.height == 0) return;
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_);
  VkViewport vp{0, 0, static_cast<float>(extent.width), static_cast<float>(extent.height), 0, 1};
  VkRect2D scissor{{0, 0}, extent};
  vkCmdSetViewport(cmd, 0, 1, &vp);
  vkCmdSetScissor(cmd, 0, 1, &scissor);
  const VkBuffer buffers[3]{positions_[f].buffer, normals_[f].buffer, uvs_.buffer};
  const VkDeviceSize offsets[3]{0, 0, 0};
  vkCmdBindVertexBuffers(cmd, 0, 3, buffers, offsets);
  vkCmdBindIndexBuffer(cmd, indices_.buffer, 0, VK_INDEX_TYPE_UINT32);
  for (const MeshPart& part : parts_) {
    if (part.material >= textures_.size()) continue;
    const Vec3 c = colors_[part.material];
    const Push push{view_proj, {c.x, c.y, c.z, 1}};
    vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(Push), &push);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 1, &textures_[part.material].set, 0, nullptr);
    vkCmdDrawIndexed(cmd, part.count, 1, part.first, 0, 0);
  }
}

}  // namespace chaos
