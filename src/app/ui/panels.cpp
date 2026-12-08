#include "app/ui/panels.h"

#include <imgui.h>

#include <cstdio>

namespace chaos {

std::vector<LineVertex> viewport_lines(const AppModel& model) {
  if (!model.clip || model.clip->times.empty()) return skeleton_lines({}, {}, {});
  const ClipV0& clip = *model.clip;
  const std::size_t joints = clip.joint_names.size();
  const std::size_t f = frame_at(clip.times, model.playback.time_s);
  std::vector<Vec3> pos(joints);
  for (std::size_t j = 0; j < joints; ++j) {
    const float* p = &clip.positions[(f * joints + j) * 3];
    pos[j] = {p[0], p[1], p[2]};
  }
  return skeleton_lines(pos, std::span(clip.confidence).subspan(f * joints, joints), clip.parents);
}

void Panels::draw(const AppModel& model, AppController& controller) {
  ImGui::DockSpaceOverViewport(0, nullptr, ImGuiDockNodeFlags_PassthruCentralNode);
  project_panel(model, controller);
  subject_panel(model, controller);
  playback_panel(model, controller);
  export_panel(model, controller);
  status_bar(model);
  camera_input();
}

void Panels::project_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Project");
  ImGui::InputText("Folder", project_dir_.data(), project_dir_.size());
  ImGui::InputText("Video", video_path_.data(), video_path_.size());
  if (ImGui::Button("New")) controller.new_project(project_dir_.data(), video_path_.data());
  ImGui::SameLine();
  if (ImGui::Button("Open")) controller.open_project(project_dir_.data());
  if (model.project) {
    ImGui::TextWrapped("Source: %s", model.project->source().string().c_str());
    if (model.project->source_missing()) ImGui::TextColored({1, 0.7f, 0.2f, 1}, "Source video is missing");
  }
  ImGui::Separator();
  if (!model.busy) {
    if (ImGui::Button("Analyse")) controller.start_analysis();
  } else {
    if (ImGui::Button("Cancel")) controller.cancel_analysis();
    ImGui::SameLine();
    ImGui::ProgressBar(model.progress.fraction.load());
  }
  if (ImGui::Button("Undo")) controller.undo();
  ImGui::SameLine();
  if (ImGui::Button("Redo")) controller.redo();
  ImGui::End();
}

void Panels::subject_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Subject");
  if (model.project && model.project->detections()) {
    const auto& frames = model.project->detections()->frames;
    std::uint32_t first = 0;
    while (first < frames.size() && frames[first].empty()) ++first;
    if (first < frames.size() && frames[first].size() > 1) {
      ImGui::Text("People on frame %u:", first);
      const auto& chosen = model.project->session().subject;
      for (std::uint32_t i = 0; i < frames[first].size(); ++i) {
        char label[64];
        std::snprintf(label, sizeof label, "Person %u (%.2f)", i, frames[first][i].box_score);
        const bool selected = chosen && chosen->frame == first && chosen->index == i;
        if (ImGui::Selectable(label, selected)) controller.select_subject({first, i});
      }
    }
    if (!ImGui::IsAnyItemActive()) height_m_ = model.project->session().subject_height_m;
    ImGui::SliderFloat("Height (m)", &height_m_, 0.5f, 2.5f, "%.2f");
    if (ImGui::IsItemDeactivatedAfterEdit()) controller.set_subject_height(height_m_);
  } else {
    ImGui::TextDisabled("Analyse a video first");
  }
  ImGui::End();
}

void Panels::playback_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Playback");
  if (model.clip && !model.clip->times.empty()) {
    Playback pb = model.playback;
    if (ImGui::Button(pb.playing ? "Pause" : "Play")) pb.playing = !pb.playing;
    double lo = 0, hi = model.clip->times.back();
    ImGui::SliderScalar("Time (s)", ImGuiDataType_Double, &pb.time_s, &lo, &hi, "%.2f");
    ImGui::SliderFloat("Speed", &pb.speed, 0.1f, 2.0f, "%.1fx");
    ImGui::Text("Frame %zu / %zu", frame_at(model.clip->times, pb.time_s) + 1, model.clip->times.size());
    controller.set_playback(pb);
  } else {
    ImGui::TextDisabled("No clip loaded");
  }
  ImGui::End();
}

void Panels::export_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Export");
  ImGui::InputText("Name", export_name_.data(), export_name_.size());
  ImGui::BeginDisabled(!model.clip || !model.project);
  if (ImGui::Button("Export .chaos")) controller.export_clip(export_name_.data());
  ImGui::EndDisabled();
  ImGui::Separator();
  ImGui::InputText("File", chaos_path_.data(), chaos_path_.size());
  if (ImGui::Button("Open .chaos")) controller.open_chaos(chaos_path_.data());
  ImGui::End();
}

void Panels::status_bar(const AppModel& model) {
  const ImGuiViewport* vp = ImGui::GetMainViewport();
  const float h = ImGui::GetFrameHeight();
  ImGui::SetNextWindowPos({vp->WorkPos.x, vp->WorkPos.y + vp->WorkSize.y - h});
  ImGui::SetNextWindowSize({vp->WorkSize.x, h});
  ImGui::Begin("##status", nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoDocking |
                   ImGuiWindowFlags_NoSavedSettings);
  ImGui::Text("%s  |  %s", gpu_label_.c_str(), model.status.c_str());
  ImGui::End();
}

// Left drag orbits, wheel zooms, unless ImGui owns the mouse.
void Panels::camera_input() {
  const ImGuiIO& io = ImGui::GetIO();
  if (io.WantCaptureMouse) return;
  if (ImGui::IsMouseDragging(ImGuiMouseButton_Left)) camera_.orbit(-io.MouseDelta.x * 0.01f, io.MouseDelta.y * 0.01f);
  if (io.MouseWheel != 0) camera_.zoom(io.MouseWheel > 0 ? 0.9f : 1.1f);
}

}  // namespace chaos
