#include "app/vk_context.h"

#include "core/log.h"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <cstring>

namespace chaos {
namespace {

std::unexpected<Error> vk_fail(std::string what, VkResult result) {
  return std::unexpected(make_error(Errc::vulkan, what + " failed (VkResult " + std::to_string(result) + ")"));
}

std::unexpected<Error> vk_fail(std::string what, const std::error_code& ec) {
  return std::unexpected(make_error(Errc::vulkan, what + ": " + ec.message()));
}

#ifndef NDEBUG
VKAPI_ATTR VkBool32 VKAPI_CALL on_validation(VkDebugUtilsMessageSeverityFlagBitsEXT severity,
                                             VkDebugUtilsMessageTypeFlagsEXT,
                                             const VkDebugUtilsMessengerCallbackDataEXT* data, void*) {
  const LogLevel level = severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT     ? LogLevel::error
                         : severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT ? LogLevel::warn
                                                                                       : LogLevel::debug;
  log(level, std::string("vulkan: ") + data->pMessage);
  return VK_FALSE;
}
#endif

void image_barrier(VkCommandBuffer cmd, VkImage image, VkImageLayout from, VkImageLayout to,
                   VkPipelineStageFlags2 src_stage, VkAccessFlags2 src_access, VkPipelineStageFlags2 dst_stage,
                   VkAccessFlags2 dst_access, VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT) {
  VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  barrier.srcStageMask = src_stage;
  barrier.srcAccessMask = src_access;
  barrier.dstStageMask = dst_stage;
  barrier.dstAccessMask = dst_access;
  barrier.oldLayout = from;
  barrier.newLayout = to;
  barrier.image = image;
  barrier.subresourceRange = {aspect, 0, 1, 0, 1};
  VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dep.imageMemoryBarrierCount = 1;
  dep.pImageMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(cmd, &dep);
}

}  // namespace

Result<std::unique_ptr<VkContext>> VkContext::create(GLFWwindow* window) {
  std::unique_ptr<VkContext> ctx(new VkContext());
  ctx->window_ = window;

  vkb::InstanceBuilder ib;
  ib.set_app_name("Chaos Engine").require_api_version(1, 3, 0).set_headless(window == nullptr);
#ifndef NDEBUG
  ib.request_validation_layers(true).set_debug_callback(on_validation);
#endif
  if (window) {
    std::uint32_t count = 0;
    const char** exts = glfwGetRequiredInstanceExtensions(&count);
    for (std::uint32_t i = 0; i < count; ++i) ib.enable_extension(exts[i]);
  }
  auto inst = ib.build();
  if (!inst) return vk_fail("create instance", inst.error());
  ctx->instance_ = inst.value();

  if (window) {
    if (VkResult r = glfwCreateWindowSurface(ctx->instance_.instance, window, nullptr, &ctx->surface_); r != VK_SUCCESS)
      return vk_fail("create window surface", r);
  }

  VkPhysicalDeviceVulkan13Features f13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
  f13.dynamicRendering = VK_TRUE;
  f13.synchronization2 = VK_TRUE;
  vkb::PhysicalDeviceSelector selector(ctx->instance_);
  selector.set_minimum_version(1, 3).set_required_features_13(f13);  // portability_subset is enabled by vk-bootstrap when present
  if (window)
    selector.set_surface(ctx->surface_);
  else
    selector.require_present(false);
  auto phys = selector.select();
  if (!phys) return vk_fail("select GPU", phys.error());

  auto dev = vkb::DeviceBuilder(phys.value()).build();
  if (!dev) return vk_fail("create device", dev.error());
  ctx->device_ = dev.value();

  auto queue = ctx->device_.get_queue(vkb::QueueType::graphics);
  auto family = ctx->device_.get_queue_index(vkb::QueueType::graphics);
  if (!queue || !family) return vk_fail("get graphics queue", queue ? family.error() : queue.error());
  ctx->queue_ = queue.value();
  ctx->queue_family_ = family.value();

  if (window) {
    if (auto r = ctx->create_swapchain(); !r) return std::unexpected(r.error());
    if (auto r = ctx->create_frames(); !r) return std::unexpected(r.error());
  }
  return ctx;
}

VkContext::~VkContext() {
  if (device_.device) {
    vkDeviceWaitIdle(device_.device);
    for (auto& f : frames_) {
      if (f.image_ready) vkDestroySemaphore(device_.device, f.image_ready, nullptr);
      if (f.in_flight) vkDestroyFence(device_.device, f.in_flight, nullptr);
      if (f.pool) vkDestroyCommandPool(device_.device, f.pool, nullptr);
    }
    destroy_swapchain_views();
    vkb::destroy_swapchain(swapchain_);
    vkb::destroy_device(device_);
  }
  if (surface_) vkb::destroy_surface(instance_, surface_);
  if (instance_.instance) vkb::destroy_instance(instance_);
}

GpuInfo VkContext::info() const {
  VkPhysicalDeviceDriverProperties driver{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DRIVER_PROPERTIES};
  VkPhysicalDeviceProperties2 props{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  props.pNext = &driver;
  vkGetPhysicalDeviceProperties2(physical_device(), &props);
  return {props.properties.deviceName, driver.driverName, props.properties.apiVersion};
}

Result<void> VkContext::create_frames() {
  for (auto& f : frames_) {
    VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pool.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    pool.queueFamilyIndex = queue_family_;
    if (VkResult r = vkCreateCommandPool(device(), &pool, nullptr, &f.pool); r != VK_SUCCESS)
      return vk_fail("create command pool", r);
    VkCommandBufferAllocateInfo alloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    alloc.commandPool = f.pool;
    alloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    alloc.commandBufferCount = 1;
    if (VkResult r = vkAllocateCommandBuffers(device(), &alloc, &f.cmd); r != VK_SUCCESS)
      return vk_fail("allocate command buffer", r);
    VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    if (VkResult r = vkCreateFence(device(), &fence, nullptr, &f.in_flight); r != VK_SUCCESS)
      return vk_fail("create fence", r);
    VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    if (VkResult r = vkCreateSemaphore(device(), &sem, nullptr, &f.image_ready); r != VK_SUCCESS)
      return vk_fail("create semaphore", r);
  }
  return {};
}

Result<void> VkContext::create_swapchain() {
  int width = 0, height = 0;
  glfwGetFramebufferSize(window_, &width, &height);
  vkb::SwapchainBuilder builder(device_, surface_);
  builder.set_desired_format({VK_FORMAT_B8G8R8A8_UNORM, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR})
      .set_desired_present_mode(VK_PRESENT_MODE_FIFO_KHR)
      .set_desired_extent(static_cast<std::uint32_t>(width), static_cast<std::uint32_t>(height))
      .set_old_swapchain(swapchain_);
  auto sc = builder.build();
  if (!sc) return vk_fail("create swapchain", sc.error());

  destroy_swapchain_views();
  vkb::destroy_swapchain(swapchain_);
  swapchain_ = sc.value();

  auto images = swapchain_.get_images();
  auto views = swapchain_.get_image_views();
  if (!images || !views) return vk_fail("get swapchain images", images ? views.error() : images.error());
  images_ = images.value();
  views_ = views.value();

  render_done_.resize(images_.size(), VK_NULL_HANDLE);
  for (auto& s : render_done_) {
    VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    if (VkResult r = vkCreateSemaphore(device(), &sem, nullptr, &s); r != VK_SUCCESS)
      return vk_fail("create semaphore", r);
  }
  return create_depth();
}

Result<void> VkContext::create_depth() {
  VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  info.imageType = VK_IMAGE_TYPE_2D;
  info.format = kDepthFormat;
  info.extent = {swapchain_.extent.width, swapchain_.extent.height, 1};
  info.mipLevels = 1;
  info.arrayLayers = 1;
  info.samples = VK_SAMPLE_COUNT_1_BIT;
  info.tiling = VK_IMAGE_TILING_OPTIMAL;
  info.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
  if (VkResult r = vkCreateImage(device(), &info, nullptr, &depth_image_); r != VK_SUCCESS) return vk_fail("create depth image", r);
  VkMemoryRequirements req{};
  vkGetImageMemoryRequirements(device(), depth_image_, &req);
  VkPhysicalDeviceMemoryProperties props{};
  vkGetPhysicalDeviceMemoryProperties(physical_device(), &props);
  std::uint32_t type = props.memoryTypeCount;
  for (std::uint32_t i = 0; i < props.memoryTypeCount && type == props.memoryTypeCount; ++i)
    if ((req.memoryTypeBits & (1u << i)) && (props.memoryTypes[i].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) type = i;
  if (type == props.memoryTypeCount) return std::unexpected(make_error(Errc::vulkan, "no device-local memory for depth"));
  VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  alloc.allocationSize = req.size;
  alloc.memoryTypeIndex = type;
  if (VkResult r = vkAllocateMemory(device(), &alloc, nullptr, &depth_memory_); r != VK_SUCCESS) return vk_fail("allocate depth", r);
  if (VkResult r = vkBindImageMemory(device(), depth_image_, depth_memory_, 0); r != VK_SUCCESS) return vk_fail("bind depth", r);
  VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
  view.image = depth_image_;
  view.viewType = VK_IMAGE_VIEW_TYPE_2D;
  view.format = kDepthFormat;
  view.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
  if (VkResult r = vkCreateImageView(device(), &view, nullptr, &depth_view_); r != VK_SUCCESS) return vk_fail("create depth view", r);
  return {};
}

void VkContext::destroy_swapchain_views() {
  if (!views_.empty()) swapchain_.destroy_image_views(views_);
  views_.clear();
  images_.clear();
  for (auto s : render_done_)
    if (s) vkDestroySemaphore(device(), s, nullptr);
  render_done_.clear();
  if (depth_view_) vkDestroyImageView(device(), depth_view_, nullptr);
  if (depth_image_) vkDestroyImage(device(), depth_image_, nullptr);
  if (depth_memory_) vkFreeMemory(device(), depth_memory_, nullptr);
  depth_view_ = VK_NULL_HANDLE;
  depth_image_ = VK_NULL_HANDLE;
  depth_memory_ = VK_NULL_HANDLE;
}

Result<bool> VkContext::recreate_swapchain() {
  int width = 0, height = 0;
  glfwGetFramebufferSize(window_, &width, &height);
  if (width == 0 || height == 0) return false;
  vkDeviceWaitIdle(device());
  if (auto r = create_swapchain(); !r) return std::unexpected(r.error());
  needs_recreate_ = false;
  log(LogLevel::debug, "swapchain recreated " + std::to_string(width) + "x" + std::to_string(height));
  return true;
}

Result<void> VkContext::draw_frame(const RecordFn& record) {
  if (!window_) return std::unexpected(make_error(Errc::vulkan, "draw_frame on a headless context"));
  if (needs_recreate_) {
    auto r = recreate_swapchain();
    if (!r) return std::unexpected(r.error());
    if (!*r) return {};
  }

  Frame& frame = frames_[frame_index_];
  if (VkResult r = vkWaitForFences(device(), 1, &frame.in_flight, VK_TRUE, UINT64_MAX); r != VK_SUCCESS)
    return vk_fail("wait for frame fence", r);

  std::uint32_t image = 0;
  VkResult acquired = vkAcquireNextImageKHR(device(), swapchain_.swapchain, UINT64_MAX, frame.image_ready,
                                            VK_NULL_HANDLE, &image);
  if (acquired == VK_ERROR_OUT_OF_DATE_KHR) {
    needs_recreate_ = true;
    return {};
  }
  if (acquired != VK_SUCCESS && acquired != VK_SUBOPTIMAL_KHR) return vk_fail("acquire image", acquired);

  if (auto r = record_and_submit(frame, image, record); !r) return r;

  VkPresentInfoKHR present{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
  present.waitSemaphoreCount = 1;
  present.pWaitSemaphores = &render_done_[image];
  present.swapchainCount = 1;
  present.pSwapchains = &swapchain_.swapchain;
  present.pImageIndices = &image;
  VkResult presented = vkQueuePresentKHR(queue_, &present);
  if (presented == VK_ERROR_OUT_OF_DATE_KHR || presented == VK_SUBOPTIMAL_KHR || acquired == VK_SUBOPTIMAL_KHR)
    needs_recreate_ = true;
  else if (presented != VK_SUCCESS)
    return vk_fail("present", presented);

  int width = 0, height = 0;
  glfwGetFramebufferSize(window_, &width, &height);
  if (static_cast<std::uint32_t>(width) != swapchain_.extent.width ||
      static_cast<std::uint32_t>(height) != swapchain_.extent.height)
    needs_recreate_ = true;

  frame_index_ = (frame_index_ + 1) % kFramesInFlight;
  return {};
}

Result<void> VkContext::record_and_submit(Frame& frame, std::uint32_t image, const RecordFn& record) {
  VkCommandBuffer cmd = frame.cmd;
  vkResetCommandBuffer(cmd, 0);
  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  if (VkResult r = vkBeginCommandBuffer(cmd, &begin); r != VK_SUCCESS) return vk_fail("begin command buffer", r);

  image_barrier(cmd, images_[image], VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, 0, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  image_barrier(cmd, depth_image_, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                VK_IMAGE_ASPECT_DEPTH_BIT);

  VkRenderingAttachmentInfo depth{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  depth.imageView = depth_view_;
  depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  depth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
  depth.clearValue.depthStencil = {1.0f, 0};

  VkRenderingAttachmentInfo color{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  color.imageView = views_[image];
  color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  color.clearValue.color = {{0.165f, 0.176f, 0.180f, 1.0f}};  // dark ash #2a2d2e
  VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  rendering.renderArea = {{0, 0}, swapchain_.extent};
  rendering.layerCount = 1;
  rendering.colorAttachmentCount = 1;
  rendering.pColorAttachments = &color;
  rendering.pDepthAttachment = &depth;
  vkCmdBeginRendering(cmd, &rendering);
  if (record) record(cmd);
  vkCmdEndRendering(cmd);

  image_barrier(cmd, images_[image], VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_NONE, 0);
  if (VkResult r = vkEndCommandBuffer(cmd); r != VK_SUCCESS) return vk_fail("end command buffer", r);

  VkSemaphoreSubmitInfo wait{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
  wait.semaphore = frame.image_ready;
  wait.stageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
  VkSemaphoreSubmitInfo signal{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
  signal.semaphore = render_done_[image];
  signal.stageMask = VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT;
  VkCommandBufferSubmitInfo cmd_info{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO};
  cmd_info.commandBuffer = cmd;
  VkSubmitInfo2 submit{VK_STRUCTURE_TYPE_SUBMIT_INFO_2};
  submit.waitSemaphoreInfoCount = 1;
  submit.pWaitSemaphoreInfos = &wait;
  submit.commandBufferInfoCount = 1;
  submit.pCommandBufferInfos = &cmd_info;
  submit.signalSemaphoreInfoCount = 1;
  submit.pSignalSemaphoreInfos = &signal;
  // Reset only once recording succeeded, so a failed frame never leaves the fence unsignaled.
  if (VkResult r = vkResetFences(device(), 1, &frame.in_flight); r != VK_SUCCESS) return vk_fail("reset fence", r);
  if (VkResult r = vkQueueSubmit2(queue_, 1, &submit, frame.in_flight); r != VK_SUCCESS) return vk_fail("submit", r);
  return {};
}

}  // namespace chaos
