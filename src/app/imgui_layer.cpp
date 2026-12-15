#include "app/imgui_layer.h"

#include "core/log.h"

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_vulkan.h>

#include <cstdlib>
#include <filesystem>
#include <string>

namespace chaos {
namespace {

void check_vk(VkResult r) {
  if (r != VK_SUCCESS) log(LogLevel::error, "imgui vulkan backend: VkResult " + std::to_string(r));
}

void apply_theme() {
  ImGui::StyleColorsDark();
  ImVec4* c = ImGui::GetStyle().Colors;
  c[ImGuiCol_WindowBg] = ImVec4(0.192f, 0.208f, 0.212f, 1.0f);          // #313536
  c[ImGuiCol_TitleBgActive] = ImVec4(0.220f, 0.239f, 0.243f, 1.0f);     // #383d3e
  c[ImGuiCol_Header] = ImVec4(0.624f, 0.812f, 0.604f, 0.30f);           // light green
  c[ImGuiCol_HeaderHovered] = ImVec4(0.624f, 0.812f, 0.604f, 0.45f);
  c[ImGuiCol_Text] = ImVec4(0.875f, 0.894f, 0.871f, 1.0f);              // #dfe4de
}

// The window arrangement, kept per user between runs; nullptr (not saved) without a home folder.
const char* layout_file() {
  static const std::string path = [] {
    const char* home = std::getenv("HOME");
    if (!home || !*home) return std::string();
    const std::filesystem::path dir = std::filesystem::path(home) / "Library/Application Support/Chaos Engine";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    return ec ? std::string() : (dir / "layout.ini").string();
  }();
  return path.empty() ? nullptr : path.c_str();
}

}  // namespace

Result<std::unique_ptr<ImGuiLayer>> ImGuiLayer::create(GLFWwindow* window, const VkContext& vk) {
  std::unique_ptr<ImGuiLayer> layer(new ImGuiLayer());
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_DockingEnable;
  ImGui::GetIO().IniFilename = layout_file();
  apply_theme();

  if (!ImGui_ImplGlfw_InitForVulkan(window, true))
    return std::unexpected(make_error(Errc::vulkan, "ImGui GLFW backend init failed"));
  layer->glfw_ready_ = true;

  VkFormat format = vk.swapchain_format();
  ImGui_ImplVulkan_InitInfo info{};
  info.ApiVersion = VK_API_VERSION_1_3;
  info.Instance = vk.instance();
  info.PhysicalDevice = vk.physical_device();
  info.Device = vk.device();
  info.QueueFamily = vk.queue_family();
  info.Queue = vk.queue();
  info.DescriptorPoolSize = IMGUI_IMPL_VULKAN_MINIMUM_SAMPLED_IMAGE_POOL_SIZE;
  info.MinImageCount = 2;
  info.ImageCount = vk.image_count() < 2 ? 2 : vk.image_count();
  info.UseDynamicRendering = true;
  info.PipelineInfoMain.PipelineRenderingCreateInfo = {VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
  info.PipelineInfoMain.PipelineRenderingCreateInfo.colorAttachmentCount = 1;
  info.PipelineInfoMain.PipelineRenderingCreateInfo.pColorAttachmentFormats = &format;
  info.PipelineInfoMain.PipelineRenderingCreateInfo.depthAttachmentFormat = vk.depth_format();
  info.CheckVkResultFn = check_vk;
  if (!ImGui_ImplVulkan_Init(&info)) return std::unexpected(make_error(Errc::vulkan, "ImGui Vulkan backend init failed"));
  layer->vulkan_ready_ = true;
  layer->device_ = vk.device();
  return layer;
}

ImGuiLayer::~ImGuiLayer() {
  if (device_) vkDeviceWaitIdle(device_);  // frames in flight still use ImGui buffers and pipeline
  if (vulkan_ready_) ImGui_ImplVulkan_Shutdown();
  if (glfw_ready_) ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
}

void ImGuiLayer::begin_frame() {
  ImGui_ImplVulkan_NewFrame();
  ImGui_ImplGlfw_NewFrame();
  ImGui::NewFrame();
}

void ImGuiLayer::end_frame() { ImGui::Render(); }

void ImGuiLayer::record(VkCommandBuffer cmd) { ImGui_ImplVulkan_RenderDrawData(ImGui::GetDrawData(), cmd); }

}  // namespace chaos
