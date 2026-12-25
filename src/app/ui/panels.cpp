#include "app/ui/panels.h"

#include "app/ui/layout.h"
#include "app/ui/score_strip.h"
#include "core/log.h"
#include "rig/texture_find.h"
#include "solve/skeleton.h"

#include <imgui.h>
#include <imgui_internal.h>  // DockBuilder

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace chaos {

std::optional<SkinnedVertices> viewport_mesh(const AppModel& model) {
  if (!model.show_rig || !model.show_mesh || !model.rig_mesh || !model.rig || !model.rig_clip || model.rig_clip->frames() == 0)
    return std::nullopt;
  const Clip& clip = *model.rig_clip;
  const std::size_t bones = clip.bone_names.size();
  if (bones != model.rig->names.size()) return std::nullopt;
  const std::size_t f = frame_at(clip, model.playback.time_s);
  const auto pose = object_space(clip.parents, clip.offsets, clip.root[f], std::span(clip.rotations).subspan(f * bones, bones));
  return skin_mesh(*model.rig_mesh, *model.rig, pose);
}

std::vector<LineVertex> viewport_lines(const AppModel& model) {
  const bool rig = model.show_rig && model.rig_clip;
  const std::optional<Clip>& shown = rig ? model.rig_clip : model.clip;
  if (!shown || shown->frames() == 0) return skeleton_lines({}, {}, {});
  const Clip& clip = *shown;
  const std::size_t bones = clip.bone_names.size();
  const std::size_t f = frame_at(clip, model.playback.time_s);
  // Forward kinematics; parents come before children.
  std::vector<Vec3> pos(bones);
  std::vector<Quat> world(bones);
  for (std::size_t b = 0; b < bones; ++b) {
    const int p = clip.parents[b];
    const Quat local = clip.rotations[f * bones + b];
    world[b] = p < 0 ? local : world[p] * local;
    pos[b] = p < 0 ? clip.root[f] : pos[p] + rotate(world[p], clip.offsets[b]);
  }
  auto lines = skeleton_lines(pos, std::span(clip.confidence).subspan(f * bones, bones), clip.parents);
  if (rig || bones != kBoneCount) return lines;  // stubs and contacts need the canonical skeleton

  // End stubs: the canonical skeleton has no joint at the head top, finger tips or toe tips.
  const float h = length(clip.offsets[LeftLowerLeg]) / 0.245f;  // thigh = 0.245 H
  const std::uint8_t contact = f < clip.contacts.size() ? clip.contacts[f] : 0;
  auto stub = [&](int b, Vec3 bind_dir, float fraction, std::uint32_t colour) {
    const Vec3 tip = pos[b] + rotate(world[b], normalize(bind_dir) * (fraction * h));
    lines.push_back({pos[b].x, pos[b].y, pos[b].z, colour});
    lines.push_back({tip.x, tip.y, tip.z, colour});
  };
  const std::uint32_t c = kLineGreen;
  stub(Head, {0, 1, 0}, kHeadTopFraction, c);
  stub(LeftHand, clip.offsets[LeftHand], kHandFraction, c);
  stub(RightHand, clip.offsets[RightHand], kHandFraction, c);
  for (auto [toes, bit] : {std::pair{LeftToes, 1}, std::pair{RightToes, 2}}) {
    const bool planted = contact & bit;
    stub(toes, {0, 0, 1}, kToeTipFraction, planted ? kLineContact : c);
    if (!planted) continue;
    // The foot segment (child = Toes) is the (Toes)th non-root bone pair in skeleton_lines' order.
    const std::size_t i = 2 * static_cast<std::size_t>(toes - 1);
    lines[i].rgba = lines[i + 1].rgba = kLineContact;
  }
  return lines;
}

void Panels::draw(const AppModel& model, AppController& controller) {
  main_menu();
  status_bar(model);
  dockspace();
  project_panel(model, controller);
  subject_panel(model, controller);
  playback_panel(model, controller);
  export_panel(model, controller);
  contacts_panel(model, controller);
  video_panel(model, controller);
  rig_panel(model, controller);
  materials_panel(model, controller);
  camera_input();
}

void Panels::main_menu() {
  if (!ImGui::BeginMainMenuBar()) return;
  if (ImGui::BeginMenu("Window")) {
    if (ImGui::MenuItem("Reset layout")) reset_layout_ = true;
    ImGui::EndMenu();
  }
  ImGui::EndMainMenuBar();
}

// The default layout is built on first run (no saved split in imgui.ini) and on Window → Reset layout.
void Panels::dockspace() {
  const ImGuiViewport* vp = ImGui::GetMainViewport();
  const ImGuiID id = ImGui::GetID("ChaosDockspace");
  const ImGuiDockNode* node = ImGui::DockBuilderGetNode(id);
  if (reset_layout_ || !node || !node->IsSplitNode()) {
    log(LogLevel::info, std::string("window layout: ") + (reset_layout_ ? "reset" : "default (first run)"));
    build_default_layout(id, vp->WorkSize);
  }
  reset_layout_ = false;
  ImGui::DockSpaceOverViewport(id, vp, ImGuiDockNodeFlags_PassthruCentralNode);
}

void Panels::path_field(const char* label, std::array<char, 1024>& path, PathKind kind, const char* hint) {
  const std::string id = std::string("##") + label, button = "..." + id;
  const float gap = ImGui::GetStyle().ItemInnerSpacing.x;
  const float button_w = ImGui::CalcTextSize("...").x + 2 * ImGui::GetStyle().FramePadding.x;
  ImGui::SetNextItemWidth(ImGui::CalcItemWidth() - button_w - gap);
  ImGui::InputTextWithHint(id.c_str(), hint, path.data(), path.size());
  ImGui::SameLine(0, gap);
  if (ImGui::Button(button.c_str())) {
    const auto picked = pick_(kind, path.data());
    log(LogLevel::debug, std::string("action browse ") + label + ": " + picked.value_or("cancelled"));
    if (picked && picked->size() < path.size()) std::snprintf(path.data(), path.size(), "%s", picked->c_str());
  }
  ImGui::SetItemTooltip("Choose in Finder");
  ImGui::SameLine(0, gap);
  ImGui::TextUnformatted(label);
}

void Panels::project_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Project");
  path_field("Folder", project_dir_, PathKind::folder);
  path_field("Video", video_path_, PathKind::video);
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
    ImGui::SameLine();
    if (ImGui::Button("Deep analysis")) controller.start_analysis(true);
    ImGui::SetItemTooltip("Also searches upside-down people and runs 3D on weak boxes. About twice as slow.");
  } else {
    if (ImGui::Button("Cancel")) controller.cancel_analysis();
    ImGui::SameLine();
    ImGui::ProgressBar(model.progress.fraction.load());
  }
  if (model.clip_stale && !model.busy) {
    if (ImGui::Button("Bake again")) controller.bake_again();
    ImGui::SetItemTooltip("The clip does not match the settings: its last bake was cancelled.");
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
    const std::uint32_t first = std::min<std::uint32_t>(video_frame_, static_cast<std::uint32_t>(frames.size()) - 1);
    if (frames.empty() || frames[first].empty()) {
      ImGui::TextDisabled("Nobody found on frame %u: draw a box in the Video view", video_frame_);
    } else {
      ImGui::Text("People on frame %u (pick in the Video view):", first);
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
    if (!ImGui::IsAnyItemActive()) hold_deg_ = model.project->session().hold_deg;
    ImGui::SliderFloat("Hold still (deg)", &hold_deg_, 0, kMaxHoldDeg, "%.1f");
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Bones that only sway less than this are held still.\nWider for poorly seen bones. 0 = off.");
    if (ImGui::IsItemDeactivatedAfterEdit()) controller.set_hold_deg(hold_deg_);
    ImGui::BeginDisabled(model.busy);
    if (ImGui::Button("Auto-tune")) controller.auto_tune();
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("Tries several Hold still values and keeps the best.");
    bool refine = model.project->session().refine;
    if (ImGui::Checkbox("Refine", &refine)) controller.set_refine(refine);
    ImGui::SetItemTooltip("Moves the pose onto the body seen in the video.\nKept only where the match improves.");
  } else {
    ImGui::TextDisabled("Analyse a video first");
  }
  ImGui::End();
}

// Shows one source frame with the detections; click a box to make it the subject, drag to draw the subject's box.
void Panels::video_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Video");
  if (!video_tex_ || !model.project || !model.project->detections() || model.project->detections()->frames.empty()) {
    ImGui::TextDisabled("Analyse a video first");
    ImGui::End();
    return;
  }
  const auto& frames = model.project->detections()->frames;
  int f = static_cast<int>(std::min<size_t>(video_frame_, frames.size() - 1));
  ImGui::SliderInt("Frame", &f, 0, static_cast<int>(frames.size()) - 1);
  video_frame_ = static_cast<std::uint32_t>(f);
  if (!model.busy) controller.show_frame(video_frame_);
  const auto& boxes = model.project->session().subject_boxes;
  ImGui::Text("%zu box(es) drawn", boxes.size());
  ImGui::SameLine();
  if (ImGui::Button("Track boxes")) controller.start_box_tracking();
  ImGui::SameLine();
  if (ImGui::Button("Clear boxes")) controller.clear_subject_boxes();
  if (!model.still) {
    ImGui::End();
    return;
  }
  const VideoStill& st = *model.still;
  if (uploaded_still_ != st.id && video_tex_->Status != ImTextureStatus_WantCreate) {
    for (int y = 0; y < st.height; ++y)
      std::memcpy(video_tex_->GetPixelsAt(0, y), &st.rgba[static_cast<size_t>(y) * st.width * 4], static_cast<size_t>(st.width) * 4);
    video_tex_->UpdateRect = {0, 0, static_cast<unsigned short>(st.width), static_cast<unsigned short>(st.height)};
    video_tex_->SetStatus(ImTextureStatus_WantUpdates);
    uploaded_still_ = st.id;
  }
  const float avail = std::max(64.0f, ImGui::GetContentRegionAvail().x);
  const float k = avail / static_cast<float>(st.width);  // screen px per still px
  const ImVec2 size{avail, static_cast<float>(st.height) * k};
  const ImVec2 o = ImGui::GetCursorScreenPos();
  const float side = static_cast<float>(VideoStill::kMaxSide);
  ImGui::Image(video_tex_->GetTexRef(), size, {0, 0}, {static_cast<float>(st.width) / side, static_cast<float>(st.height) / side});
  const float to_screen = st.scale * k;  // screen px per source px
  auto screen = [&](float x, float y) { return ImVec2{o.x + x * to_screen, o.y + y * to_screen}; };
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const auto& chosen = model.project->session().subject;
  const auto& here = frames[st.frame < frames.size() ? st.frame : 0];
  for (std::uint32_t i = 0; i < here.size(); ++i) {
    const auto& b = here[i].box;
    const bool picked = chosen && chosen->frame == st.frame && chosen->index == i;
    dl->AddRect(screen(b[0], b[1]), screen(b[2], b[3]), picked ? IM_COL32(80, 255, 80, 255) : IM_COL32(255, 200, 60, 200), 0, 0, picked ? 3.0f : 1.5f);
  }
  if (auto key = box_at(boxes, st.frame))
    dl->AddRect(screen((*key)[0], (*key)[1]), screen((*key)[2], (*key)[3]), IM_COL32(80, 160, 255, 255), 0, 0, 2.0f);

  // Mouse: a click picks the smallest detection under it; a drag draws a box.
  ImGui::SetCursorScreenPos(o);
  ImGui::InvisibleButton("##video", size);
  const ImVec2 m = ImGui::GetMousePos();
  const std::array<float, 2> src{(m.x - o.x) / to_screen, (m.y - o.y) / to_screen};
  if (ImGui::IsItemActivated()) {
    dragging_ = true;
    drag_from_ = src;
  }
  if (dragging_ && ImGui::IsMouseDown(ImGuiMouseButton_Left))
    dl->AddRect(screen(drag_from_[0], drag_from_[1]), m, IM_COL32(80, 160, 255, 255), 0, 0, 2.0f);
  if (dragging_ && ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
    dragging_ = false;
    const std::array<float, 4> box{std::min(drag_from_[0], src[0]), std::min(drag_from_[1], src[1]),
                                   std::max(drag_from_[0], src[0]), std::max(drag_from_[1], src[1])};
    if ((box[2] - box[0]) * to_screen > 8 && (box[3] - box[1]) * to_screen > 8) {
      controller.add_subject_box({st.frame, box});
    } else {
      int best = -1;
      float best_area = 0;
      for (int i = 0; i < static_cast<int>(here.size()); ++i) {
        const auto& b = here[i].box;
        const float area = (b[2] - b[0]) * (b[3] - b[1]);
        if (src[0] >= b[0] && src[0] <= b[2] && src[1] >= b[1] && src[1] <= b[3] && (best < 0 || area < best_area))
          best = i, best_area = area;
      }
      if (best >= 0) controller.select_subject({st.frame, static_cast<std::uint32_t>(best)});
    }
  }
  ImGui::End();
}

namespace {

// A measure that may be unknown (negative).
void measure_text(const char* name, float value, const char* unit) {
  if (value < 0) ImGui::Text("%s: not known", name);
  else ImGui::Text("%s: %.1f %s", name, value, unit);
}

template <class Score>
void match_strip(const char* label, const std::vector<std::optional<Score>>& scores, std::size_t frame, const Clip& clip, Playback& pb) {
  const auto hit = score_strip(label, scores.size(), frame, [&](std::size_t f) { return scores[f] ? std::optional(scores[f]->match) : std::nullopt; });
  if (hit) {
    pb.playing = false;
    pb.time_s = clip.start_s + static_cast<double>(*hit) / clip.rate_hz;
  }
  ImGui::SameLine(0, ImGui::GetStyle().ItemInnerSpacing.x);
  const float mean = mean_match(scores);
  if (mean < 0) ImGui::Text("%s: not seen", label);
  else ImGui::Text("%s: %.0f", label, mean);
}

}  // namespace

void Panels::scores_view(const AppModel& model, Playback& pb) {
  if (!model.scores) {
    if (!model.scores_error.empty()) ImGui::TextDisabled("No scores: %s", model.scores_error.c_str());
    return;
  }
  const ClipScores& s = *model.scores;
  const std::size_t f = frame_at(*model.clip, pb.time_s);
  match_strip("Video match", s.video, f, *model.clip, pb);
  if (!s.rig.empty()) match_strip("Rig match", s.rig, f, *model.clip, pb);
  if (f < s.video.size() && s.video[f]) {
    const VideoScore& v = *s.video[f];
    ImGui::Text("2D error: %.1f px (%.1f%% of the body)", v.err_px, v.err_pct);
    measure_text("Against the 3D guess: position", v.pos_cm, "cm");
    measure_text("  limb direction", v.dir_deg, "deg");
    measure_text("  elbow and knee bend", v.bend_deg, "deg");
    ImGui::Text("Planted feet: %s", v.feet_hold ? "hold" : "slide");
  } else {
    ImGui::TextDisabled("The subject is not seen on this frame");
  }
  if (f < s.rig.size() && s.rig[f]) ImGui::Text("Rig: limbs off by %.1f deg, feet slide %.1f cm", s.rig[f]->dir_deg, s.rig[f]->slide_cm);
}

void Panels::playback_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Playback");
  if (model.clip && model.clip->frames() > 0) {
    Playback pb = model.playback;
    if (ImGui::Button(pb.playing ? "Pause" : "Play")) pb.playing = !pb.playing;
    double lo = model.clip->start_s, hi = clip_end_s(*model.clip);
    ImGui::SliderScalar("Time (s)", ImGuiDataType_Double, &pb.time_s, &lo, &hi, "%.2f");
    ImGui::SliderFloat("Speed", &pb.speed, 0.1f, 2.0f, "%.1fx");
    ImGui::Text("Frame %zu / %zu", frame_at(*model.clip, pb.time_s) + 1, model.clip->frames());
    scores_view(model, pb);
    controller.set_playback(pb);
  } else {
    ImGui::TextDisabled("No clip loaded");
  }
  ImGui::End();
}

void Panels::contacts_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Contacts");
  if (model.clip && model.clip->contacts.size() == model.clip->frames() && model.clip->frames() > 0) {
    const auto& c = model.clip->contacts;
    const std::size_t f = frame_at(*model.clip, model.playback.time_s);
    const std::size_t shown = contact_frame_;
    for (auto [label, foot] : {std::pair{"Left", Foot::left}, std::pair{"Right", Foot::right}}) {
      const int bit = 1 << static_cast<int>(foot);
      const bool planted = c[f] & bit;
      auto& range = contact_range_[static_cast<int>(foot)];
      if (f != shown) {
        // Default range: the contiguous run (planted or free) around the playhead.
        std::size_t first = f, last = f;
        while (first > 0 && bool(c[first - 1] & bit) == planted) --first;
        while (last + 1 < c.size() && bool(c[last + 1] & bit) == planted) ++last;
        range = {static_cast<int>(first) + 1, static_cast<int>(last) + 1};
      }
      ImGui::PushID(label);
      ImGui::Text("%s: %s", label, planted ? "planted" : "free");
      ImGui::InputInt2("Frames", range.data());
      const int n = static_cast<int>(c.size());
      range = {std::clamp(range[0], 1, n), std::clamp(range[1], 1, n)};
      const auto lo = static_cast<std::uint32_t>(std::min(range[0], range[1]) - 1);
      const auto hi = static_cast<std::uint32_t>(std::max(range[0], range[1]) - 1);
      if (ImGui::Button("Plant")) controller.set_contact({foot, lo, hi, true});
      ImGui::SameLine();
      if (ImGui::Button("Free")) controller.set_contact({foot, lo, hi, false});
      ImGui::PopID();
    }
    contact_frame_ = f;
  } else {
    ImGui::TextDisabled("No clip loaded");
  }
  ImGui::End();
}

void Panels::rig_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Rig");
  path_field("FBX", rig_path_, PathKind::rig);
  ImGui::BeginDisabled(!model.clip || !model.project);
  if (ImGui::Button("Load rig")) controller.load_rig(rig_path_.data());
  ImGui::EndDisabled();
  if (!model.rig || !model.bone_map) {
    ImGui::TextDisabled("No rig loaded.");
    ImGui::End();
    return;
  }
  const Rig& rig = *model.rig;
  const BoneMap& map = *model.bone_map;
  bool show = model.show_rig;
  if (ImGui::Checkbox("Show rig", &show)) controller.set_show_rig(show);
  ImGui::SameLine();
  bool mesh = model.show_mesh;
  ImGui::BeginDisabled(!model.rig_mesh);
  if (ImGui::Checkbox("Mesh", &mesh)) controller.set_show_mesh(mesh);
  ImGui::SetItemTooltip("Untick to see the bones inside the mesh");
  ImGui::EndDisabled();
  ImGui::SameLine();
  ImGui::Text("%zu bones", rig.names.size());
  if (map.ambiguous) {
    ImGui::TextColored({1.0f, 0.8f, 0.2f, 1.0f}, "Check the mapping: some bones were matched by shape, not name.");
    // Any fix marks the mapping as reviewed; re-stating Hips changes nothing else.
    if (ImGui::Button("Mapping looks right") && map.rig_bone[Hips] >= 0)
      controller.map_bone(Hips, rig.names[static_cast<std::size_t>(map.rig_bone[Hips])]);
  }
  if (ImGui::BeginTable("bones", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, {0, 360})) {
    for (int b = 0; b < kBoneCount; ++b) {
      const auto bi = static_cast<std::size_t>(b);
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(kBoneNames[bi].data());
      ImGui::TableSetColumnIndex(1);
      const int current = map.rig_bone[bi];
      ImGui::PushID(b);
      ImGui::SetNextItemWidth(-1);
      if (ImGui::BeginCombo("##rig", current < 0 ? "(none)" : rig.names[static_cast<std::size_t>(current)].c_str())) {
        if (ImGui::Selectable("(none)", current < 0) && current >= 0) controller.map_bone(b, "");
        for (std::size_t r = 0; r < rig.names.size(); ++r)
          if (ImGui::Selectable(rig.names[r].c_str(), static_cast<int>(r) == current) && static_cast<int>(r) != current)
            controller.map_bone(b, rig.names[r]);
        ImGui::EndCombo();
      }
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  ImGui::End();
}

void Panels::materials_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Materials");
  if (!model.rig_mesh) {
    ImGui::TextDisabled(model.rig ? "This rig has no meshes." : "No rig loaded.");
    ImGui::End();
    return;
  }
  if (model.materials.empty()) ImGui::TextDisabled("This rig has no meshes.");
  if (ImGui::BeginTable("materials", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame)) {
    ImGui::TableSetupColumn("Colour", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableSetupColumn("Material");
    ImGui::TableSetupColumn("Texture");
    ImGui::TableHeadersRow();
    for (std::size_t m = 0; m < model.materials.size(); ++m) {
      const MaterialView& v = model.materials[m];
      ImGui::PushID(static_cast<int>(m));
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      // Drag edits a local copy; one command is sent when the drag ends.
      std::array<float, 3> c = color_active_ && color_material_ == m ? color_edit_ : std::array{v.color.x, v.color.y, v.color.z};
      if (ImGui::ColorEdit3("##colour", c.data(), ImGuiColorEditFlags_NoInputs)) {
        color_material_ = m;
        color_edit_ = c;
        color_active_ = true;
      }
      if (ImGui::IsItemDeactivatedAfterEdit() && color_active_ && color_material_ == m) {
        color_active_ = false;
        controller.set_material_color(v.name, {color_edit_[0], color_edit_[1], color_edit_[2]});
      }
      ImGui::TableSetColumnIndex(1);
      ImGui::TextUnformatted(v.name.c_str());
      if (v.overridden) {
        ImGui::SameLine();
        ImGui::TextDisabled("(changed)");
      }
      ImGui::TableSetColumnIndex(2);
      material_picker(model, controller, m);
      const std::string& named = model.rig_mesh->materials[m].texture;
      if (!v.texture_path.empty() && !v.found)
        ImGui::TextColored({1.0f, 0.4f, 0.4f, 1.0f}, "missing");
      else if (v.found && !v.readable)
        ImGui::TextColored({1.0f, 0.8f, 0.2f, 1.0f}, "unreadable");
      else if (v.texture_path.empty() && !named.empty() && !v.overridden)
        ImGui::TextColored({1.0f, 0.4f, 0.4f, 1.0f}, "missing: %s", texture_file_name(named).c_str());
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  ImGui::End();
}

// Combo of the image files found under the rig's folder, "(none)", and a typed path.
void Panels::material_picker(const AppModel& model, AppController& controller, std::size_t m) {
  const MaterialView& v = model.materials[m];
  const std::string current = v.texture_path.empty() ? "(none)" : std::filesystem::path(v.texture_path).filename().string();
  ImGui::SetNextItemWidth(-1);
  if (!ImGui::BeginCombo("##texture", current.c_str(), ImGuiComboFlags_HeightLarge)) return;
  if (ImGui::Selectable("(none)", v.texture_path.empty()) && !v.texture_path.empty()) controller.set_material_texture(v.name, "");
  for (const auto& path : model.texture_candidates) {
    const std::string p = path.string();
    if (ImGui::Selectable(path.filename().string().c_str(), p == v.texture_path) && p != v.texture_path)
      controller.set_material_texture(v.name, p);
    ImGui::SetItemTooltip("%s", p.c_str());
  }
  ImGui::Separator();
  ImGui::PushItemWidth(260);
  path_field("Other", texture_path_, PathKind::image, "other image file path");
  ImGui::PopItemWidth();
  ImGui::SameLine();
  ImGui::BeginDisabled(texture_path_[0] == 0);
  if (ImGui::Button("Use")) {
    controller.set_material_texture(v.name, texture_path_.data());
    texture_path_[0] = 0;
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndDisabled();
  ImGui::EndCombo();
}

void Panels::export_panel(const AppModel& model, AppController& controller) {
  ImGui::Begin("Export");
  ImGui::InputText("Name", export_name_.data(), export_name_.size());
  ImGui::BeginDisabled(!model.clip || !model.project || model.clip_stale);
  if (ImGui::Button("Export .chaos")) controller.export_clip(export_name_.data());
  ImGui::EndDisabled();
  ImGui::Separator();
  path_field("File", chaos_path_, PathKind::clip);
  if (ImGui::Button("Open .chaos")) controller.open_chaos(chaos_path_.data());
  ImGui::End();
}

void Panels::status_bar(const AppModel& model) {
  // A viewport side bar takes its height out of the work area, so docked windows end above it. One line high: the
  // default window padding would push the text out of it.
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {ImGui::GetStyle().WindowPadding.x, ImGui::GetStyle().FramePadding.y});
  if (ImGui::BeginViewportSideBar("##status", ImGui::GetMainViewport(), ImGuiDir_Down, ImGui::GetFrameHeight(),
                                  ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoSavedSettings))
    ImGui::Text("%s  |  %s", gpu_label_.c_str(), model.status.c_str());
  ImGui::End();
  ImGui::PopStyleVar();
}

// Left drag orbits, wheel zooms, unless ImGui owns the mouse.
void Panels::camera_input() {
  const ImGuiIO& io = ImGui::GetIO();
  if (io.WantCaptureMouse) return;
  if (ImGui::IsMouseDragging(ImGuiMouseButton_Left)) camera_.orbit(-io.MouseDelta.x * 0.01f, io.MouseDelta.y * 0.01f);
  if (io.MouseWheel != 0) camera_.zoom(io.MouseWheel > 0 ? 0.9f : 1.1f);
}

}  // namespace chaos
