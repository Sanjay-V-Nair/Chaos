#include "app/skeleton_renderer.h"

#include <algorithm>
#include <cstring>
#include <string>

namespace chaos {
namespace {

constexpr std::uint32_t kVertSpv[] = {
#include "lines.vert.inc"
};
constexpr std::uint32_t kFragSpv[] = {
#include "lines.frag.inc"
};

std::unexpected<Error> vk_fail(const char* what, VkResult r) {
  return std::unexpected(make_error(Errc::vulkan, std::string(what) + " failed: VkResult " + std::to_string(r)));
}

std::uint32_t colour_for(float confidence) {
  if (confidence >= 0.5f) return kLineGreen;
  if (confidence > 0.f) return kLineAmber;
  return kLineRed;
}

Result<VkShaderModule> make_module(VkDevice device, std::span<const std::uint32_t> words) {
  VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  info.codeSize = words.size_bytes();
  info.pCode = words.data();
  VkShaderModule m = VK_NULL_HANDLE;
  if (VkResult r = vkCreateShaderModule(device, &info, nullptr, &m); r != VK_SUCCESS)
    return vk_fail("create shader module", r);
  return m;
}

}  // namespace

std::vector<LineVertex> skeleton_lines(std::span<const Vec3> joints, std::span<const float> confidence,
                                       std::span<const std::int16_t> parents) {
  std::vector<LineVertex> v;
  const std::size_t n = std::min({joints.size(), confidence.size(), parents.size()});
  for (std::size_t j = 0; j < n; ++j) {
    const auto p = parents[j];
    if (p < 0 || static_cast<std::size_t>(p) >= n) continue;
    const std::uint32_t c = colour_for(confidence[j]);
    v.push_back({joints[j].x, joints[j].y, joints[j].z, c});
    v.push_back({joints[p].x, joints[p].y, joints[p].z, c});
  }
  for (int i = -5; i <= 5; ++i) {
    const auto f = static_cast<float>(i);
    v.push_back({f, 0, -5, kLineGrid});
    v.push_back({f, 0, 5, kLineGrid});
    v.push_back({-5, 0, f, kLineGrid});
    v.push_back({5, 0, f, kLineGrid});
  }
  return v;
}

Result<std::unique_ptr<SkeletonRenderer>> SkeletonRenderer::create(const VkContext& vk, std::uint32_t max_vertices) {
  std::unique_ptr<SkeletonRenderer> r(new SkeletonRenderer(vk));
  r->max_vertices_ = max_vertices;
  if (auto p = r->create_pipeline(); !p) return std::unexpected(p.error());
  if (auto b = r->create_buffers(); !b) return std::unexpected(b.error());
  return r;
}

SkeletonRenderer::~SkeletonRenderer() {
  VkDevice device = vk_.device();
  vkDeviceWaitIdle(device);
  for (auto& f : frames_) {
    if (f.mapped) vkUnmapMemory(device, f.memory);
    vkDestroyBuffer(device, f.buffer, nullptr);
    vkFreeMemory(device, f.memory, nullptr);
  }
  vkDestroyPipeline(device, pipeline_, nullptr);
  vkDestroyPipelineLayout(device, layout_, nullptr);
}

Result<void> SkeletonRenderer::create_pipeline() {
  VkDevice device = vk_.device();
  VkPushConstantRange push{VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(Mat4)};
  VkPipelineLayoutCreateInfo layout_info{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  layout_info.pushConstantRangeCount = 1;
  layout_info.pPushConstantRanges = &push;
  if (VkResult r = vkCreatePipelineLayout(device, &layout_info, nullptr, &layout_); r != VK_SUCCESS)
    return vk_fail("create pipeline layout", r);

  auto vert = make_module(device, kVertSpv);
  if (!vert) return std::unexpected(vert.error());
  auto frag = make_module(device, kFragSpv);
  if (!frag) {
    vkDestroyShaderModule(device, *vert, nullptr);
    return std::unexpected(frag.error());
  }

  VkPipelineShaderStageCreateInfo stages[2]{};
  stages[0] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_VERTEX_BIT, *vert, "main"};
  stages[1] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_FRAGMENT_BIT, *frag, "main"};

  VkVertexInputBindingDescription binding{0, sizeof(LineVertex), VK_VERTEX_INPUT_RATE_VERTEX};
  VkVertexInputAttributeDescription attrs[2]{{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(LineVertex, x)},
                                             {1, 0, VK_FORMAT_R8G8B8A8_UNORM, offsetof(LineVertex, rgba)}};
  VkPipelineVertexInputStateCreateInfo vertex_input{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
  vertex_input.vertexBindingDescriptionCount = 1;
  vertex_input.pVertexBindingDescriptions = &binding;
  vertex_input.vertexAttributeDescriptionCount = 2;
  vertex_input.pVertexAttributeDescriptions = attrs;

  VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
  assembly.topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST;
  VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
  viewport.viewportCount = 1;
  viewport.scissorCount = 1;
  VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
  raster.polygonMode = VK_POLYGON_MODE_FILL;
  raster.cullMode = VK_CULL_MODE_NONE;
  raster.lineWidth = 1.f;
  VkPipelineMultisampleStateCreateInfo multisample{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
  multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
  VkPipelineColorBlendAttachmentState blend_attachment{};
  blend_attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT |
                                    VK_COLOR_COMPONENT_A_BIT;
  VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
  blend.attachmentCount = 1;
  blend.pAttachments = &blend_attachment;
  VkDynamicState dyn_states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
  VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
  dynamic.dynamicStateCount = 2;
  dynamic.pDynamicStates = dyn_states;

  const VkFormat format = vk_.swapchain_format();
  VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
  rendering.colorAttachmentCount = 1;
  rendering.pColorAttachmentFormats = &format;
  rendering.depthAttachmentFormat = vk_.depth_format();
  // Depth-tested so the mesh hides the floor grid; no writes, so lines never hide each other.
  VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
  depth.depthTestEnable = VK_TRUE;
  depth.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;

  VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
  info.pNext = &rendering;
  info.stageCount = 2;
  info.pStages = stages;
  info.pVertexInputState = &vertex_input;
  info.pInputAssemblyState = &assembly;
  info.pViewportState = &viewport;
  info.pRasterizationState = &raster;
  info.pMultisampleState = &multisample;
  info.pColorBlendState = &blend;
  info.pDepthStencilState = &depth;
  info.pDynamicState = &dynamic;
  info.layout = layout_;
  VkResult r = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &pipeline_);
  vkDestroyShaderModule(device, *vert, nullptr);
  vkDestroyShaderModule(device, *frag, nullptr);
  if (r != VK_SUCCESS) return vk_fail("create line pipeline", r);
  return {};
}

// shortcut: plain vkAllocateMemory per buffer, switch to VMA when buffers multiply.
Result<void> SkeletonRenderer::create_buffers() {
  VkDevice device = vk_.device();
  VkPhysicalDeviceMemoryProperties props{};
  vkGetPhysicalDeviceMemoryProperties(vk_.physical_device(), &props);
  constexpr VkMemoryPropertyFlags kWanted = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;

  for (auto& f : frames_) {
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = sizeof(LineVertex) * max_vertices_;
    info.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (VkResult r = vkCreateBuffer(device, &info, nullptr, &f.buffer); r != VK_SUCCESS)
      return vk_fail("create line buffer", r);

    VkMemoryRequirements req{};
    vkGetBufferMemoryRequirements(device, f.buffer, &req);
    std::uint32_t type = props.memoryTypeCount;
    for (std::uint32_t i = 0; i < props.memoryTypeCount; ++i)
      if ((req.memoryTypeBits & (1u << i)) && (props.memoryTypes[i].propertyFlags & kWanted) == kWanted) {
        type = i;
        break;
      }
    if (type == props.memoryTypeCount)
      return std::unexpected(make_error(Errc::vulkan, "no host-visible coherent memory for line buffer"));

    VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = type;
    if (VkResult r = vkAllocateMemory(device, &alloc, nullptr, &f.memory); r != VK_SUCCESS)
      return vk_fail("allocate line buffer", r);
    if (VkResult r = vkBindBufferMemory(device, f.buffer, f.memory, 0); r != VK_SUCCESS)
      return vk_fail("bind line buffer", r);
    if (VkResult r = vkMapMemory(device, f.memory, 0, VK_WHOLE_SIZE, 0, &f.mapped); r != VK_SUCCESS)
      return vk_fail("map line buffer", r);
  }
  return {};
}

void SkeletonRenderer::set_lines(std::span<const LineVertex> vertices) {
  FrameBuffer& f = frames_[vk_.frame_index()];
  f.count = static_cast<std::uint32_t>(std::min<std::size_t>(vertices.size(), max_vertices_));
  std::memcpy(f.mapped, vertices.data(), f.count * sizeof(LineVertex));
}

void SkeletonRenderer::record(VkCommandBuffer cmd, VkExtent2D extent, const Mat4& view_proj) {
  const FrameBuffer& f = frames_[vk_.frame_index()];
  if (f.count == 0 || extent.width == 0 || extent.height == 0) return;
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_);
  VkViewport vp{0, 0, static_cast<float>(extent.width), static_cast<float>(extent.height), 0, 1};
  VkRect2D scissor{{0, 0}, extent};
  vkCmdSetViewport(cmd, 0, 1, &vp);
  vkCmdSetScissor(cmd, 0, 1, &scissor);
  vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(Mat4), view_proj.data());
  VkDeviceSize offset = 0;
  vkCmdBindVertexBuffers(cmd, 0, 1, &f.buffer, &offset);
  vkCmdDraw(cmd, f.count, 1, 0, 0);
}

}  // namespace chaos
