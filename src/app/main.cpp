#include "app/bake_cli.h"
#include "app/imgui_layer.h"
#include "app/mesh_renderer.h"
#include "app/skeleton_renderer.h"
#include "app/ui/panels.h"
#include "app/vk_context.h"
#include "core/log.h"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_internal.h>  // RegisterUserTexture

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <csignal>
#include <cstdio>
#include <string_view>

namespace {

// Set by SIGINT/SIGTERM so Ctrl+C in a terminal shuts down through the normal path.
volatile std::sig_atomic_t g_quit = 0;

void print_gpu(const chaos::GpuInfo& gpu) {
  std::printf("device: %s\ndriver: %s\napi: %u.%u.%u\n", gpu.device_name.c_str(), gpu.driver_name.c_str(),
              VK_API_VERSION_MAJOR(gpu.api_version), VK_API_VERSION_MINOR(gpu.api_version),
              VK_API_VERSION_PATCH(gpu.api_version));
}

int fail(const chaos::Error& e) {
  std::fprintf(stderr, "error: %s: %s\n", std::string(chaos::to_string(e.code)).c_str(), e.message.c_str());
  if (!chaos::log_file_path().empty())
    chaos::log(chaos::LogLevel::debug, "fatal error: " + std::string(chaos::to_string(e.code)) + ": " + e.message);  // file only
  return 1;
}

int run_probe() {
  auto vk = chaos::VkContext::create(nullptr);
  if (!vk) return fail(vk.error());
  print_gpu((*vk)->info());
  return 0;
}

int run_window(GLFWwindow* window, const chaos::PoseModelPaths& models) {
  auto vk = chaos::VkContext::create(window);
  if (!vk) return fail(vk.error());
  ImTextureData video_tex;  // declared before ui: ImGui's Vulkan shutdown frees its GPU image, then this goes
  auto ui = chaos::ImGuiLayer::create(window, **vk);
  if (!ui) return fail(ui.error());
  video_tex.Create(ImTextureFormat_RGBA32, chaos::VideoStill::kMaxSide, chaos::VideoStill::kMaxSide);
  ImGui::RegisterUserTexture(&video_tex);
  auto skeleton = chaos::SkeletonRenderer::create(**vk);
  if (!skeleton) return fail(skeleton.error());
  auto mesh = chaos::MeshRenderer::create(**vk, (*vk)->swapchain_format(), (*vk)->depth_format());
  if (!mesh) return fail(mesh.error());
  std::uint64_t uploaded_mesh = 0;  // AppModel::mesh_version on the GPU
  const chaos::GpuInfo gpu = (*vk)->info();
  chaos::log(chaos::LogLevel::info, "GPU: " + gpu.device_name + " / " + gpu.driver_name);

  chaos::AppModel model;
  chaos::AppController controller(model, models);  // destroyed first: joins the worker before model goes
  chaos::Panels panels(gpu.device_name + " / " + gpu.driver_name, &video_tex);

  while (!glfwWindowShouldClose(window) && !g_quit) {
    glfwPollEvents();
    if (glfwGetWindowAttrib(window, GLFW_ICONIFIED)) {
      glfwWaitEventsTimeout(0.1);  // minimized: sleep, but still notice g_quit
      continue;
    }
    (*ui)->begin_frame();
    panels.draw(model, controller);
    (*ui)->end_frame();  // always closes the ImGui frame, also when draw_frame skips it
    controller.tick(ImGui::GetIO().DeltaTime);
    if (model.mesh_version != uploaded_mesh) {
      uploaded_mesh = model.mesh_version;
      std::vector<chaos::Vec3> colors;
      for (const auto& m : model.materials) colors.push_back(m.color);
      const chaos::RigMesh none;
      const bool has = model.rig_mesh && model.materials.size() == model.rig_mesh->materials.size();
      const auto t0 = std::chrono::steady_clock::now();
      const chaos::RigMesh& shown = has ? *model.rig_mesh : none;
      if (auto up = (*mesh)->upload(shown, model.textures, colors); !up)
        chaos::log(chaos::LogLevel::error, "rig mesh upload: " + up.error().message);
      else
        chaos::log(chaos::LogLevel::debug, "rig mesh uploaded: " + std::to_string(shown.positions.size()) + " corners, " +
                                               std::to_string(shown.materials.size()) + " materials, " +
                                               std::to_string(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()) + " s");
    }
    const auto lines = chaos::viewport_lines(model);
    const auto skinned = chaos::viewport_mesh(model);
    auto drawn = (*vk)->draw_frame([&](VkCommandBuffer cmd) {
      const VkExtent2D ext = (*vk)->extent();
      const chaos::Mat4 view_proj = panels.camera().view_proj(static_cast<float>(ext.width) / std::max(1u, ext.height));
      if (skinned) {
        (*mesh)->set_pose(*skinned);
        (*mesh)->record(cmd, ext, view_proj);
      }
      (*skeleton)->set_lines(lines);
      (*skeleton)->record(cmd, ext, view_proj);
      (*ui)->record(cmd);
    });
    if (!drawn) return fail(drawn.error());
  }
  chaos::log(chaos::LogLevel::info, "window closed");
  return 0;  // locals are destroyed in reverse order: controller, then skeleton, ui, vk
}

// Last line of defence: an exception escaping the loop is reported instead of terminating.
int guarded_run(GLFWwindow* window, const chaos::PoseModelPaths& models) {
  auto r = chaos::guarded([&]() -> chaos::Result<int> { return run_window(window, models); });
  return r ? *r : fail(r.error());
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && std::string_view(argv[1]) == "--probe") return run_probe();
  // shortcut: model paths point into the build tree; bundling comes in phase 6.
  const chaos::PoseModelPaths models{CHAOS_YOLOX_ONNX, CHAOS_RTMPOSE_ONNX, CHAOS_SAM3DB_DIR};
  // Line-buffered: once the box-tracking models have run, process teardown drops a full stdout buffer.
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  if (argc > 1 && std::string_view(argv[1]) == "--bake") return chaos::run_bake(argc, argv, models);
  if (argc > 1 && std::string_view(argv[1]) == "--eval") return chaos::run_eval(argc, argv, models);

  // The event log for this run: what happened, in order, for whoever debugs it next (including an agent).
  if (const char* home = std::getenv("HOME"); home && *home) {
    if (auto path = chaos::open_log_file(std::filesystem::path(home) / "Library/Logs/Chaos Engine")) {
      chaos::install_crash_log();
      std::fprintf(stderr, "event log: %s\n", path->c_str());
    } else {
      chaos::log(chaos::LogLevel::warn, path.error().message);
    }
  }
  {
    std::string args;
    for (int i = 0; i < argc; ++i) args += std::string(i ? " " : "") + argv[i];
    std::error_code ec;
    chaos::log(chaos::LogLevel::info, "start: " + args + " (cwd " + std::filesystem::current_path(ec).string() + ")");
  }
  std::signal(SIGINT, [](int) { g_quit = 1; });
  std::signal(SIGTERM, [](int) { g_quit = 1; });
  glfwSetErrorCallback([](int code, const char* msg) {
    chaos::log(chaos::LogLevel::error, "glfw " + std::to_string(code) + ": " + msg);
  });
  if (!glfwInit()) return fail(chaos::make_error(chaos::Errc::vulkan, "glfwInit failed"));
  glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
  GLFWwindow* window = glfwCreateWindow(1280, 800, "Chaos Engine", nullptr, nullptr);
  if (window) {
    glfwSetFramebufferSizeCallback(window, [](GLFWwindow*, int w, int h) {
      chaos::log(chaos::LogLevel::debug, "window framebuffer " + std::to_string(w) + "x" + std::to_string(h));
    });
    glfwSetWindowIconifyCallback(window, [](GLFWwindow*, int on) {
      chaos::log(chaos::LogLevel::debug, std::string("window ") + (on ? "minimized" : "restored"));
    });
    glfwSetWindowFocusCallback(window, [](GLFWwindow*, int on) {
      chaos::log(chaos::LogLevel::debug, std::string("window focus ") + (on ? "gained" : "lost"));
    });
  }
  int code = window ? guarded_run(window, models) : fail(chaos::make_error(chaos::Errc::vulkan, "cannot create window"));
  if (window) glfwDestroyWindow(window);
  glfwTerminate();
  chaos::log(chaos::LogLevel::info, "exit code " + std::to_string(code));
  return code;
}
