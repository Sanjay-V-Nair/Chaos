#include "project/analyze.h"

#include "rig/fbx_import.h"
#include "rig/retarget.h"

#include "core/log.h"
#include "media/shot_cuts.h"
#include "media/video_decoder.h"
#include "pose2d/subject_track.h"
#include "solve/solve_clip.h"

#include <algorithm>
#include <charconv>
#include <cmath>

namespace chaos {

Result<DetectionCache> analyze_video(const std::filesystem::path& video, const std::string& source_hash,
                                     PoseEstimator& pose, BodyEstimator& body, Progress& progress, bool deep) {
  progress.fraction = 0;
  auto dec = VideoDecoder::open(video);
  if (!dec) return std::unexpected(dec.error());
  const double duration = (*dec)->info().duration_s;

  DetectionCache cache{source_hash, {}, {}, {}};
  std::vector<std::array<float, kLumaBins>> hist;
  auto lift = [&](FrameDetections& people, ImageView v) -> Result<void> {
    for (Pose2D& p : people) {
      if (!wants_3d(p.box_score, deep)) continue;
      if (progress.cancel) return std::unexpected(make_error(Errc::cancelled, "analysis cancelled"));
      auto b = body.estimate(v, p.box);
      if (!b) return std::unexpected(b.error());
      p.kp3d = b->kp;
      p.has_3d = true;
    }
    return {};
  };
  // Frames after the last 3D keyframe `key`, kept until their bundle is settled.
  struct Held {
    std::vector<std::uint8_t> rgb;
    int width, height;
  };
  std::vector<Held> held;
  size_t key = 0, step = 1, lifted = 1;
  auto settle = [&]() -> Result<void> {
    const size_t end = key + held.size();
    std::span<FrameDetections> inner(cache.frames.data() + key + 1, held.size() - 1);
    const bool ok = bundle_ok(cache.frames[key], inner, cache.frames[end], deep);
    for (size_t i = ok ? held.size() - 1 : 0; i < held.size(); ++i, ++lifted)
      if (auto r = lift(cache.frames[key + 1 + i], {held[i].rgb.data(), held[i].width, held[i].height}); !r) return r;
    if (ok) fill_bundle(cache.frames[key], inner, cache.frames[end]);
    key = end;
    held.clear();
    step = next_bundle_step(step, ok);
    return {};
  };
  for (;;) {
    if (progress.cancel) return std::unexpected(make_error(Errc::cancelled, "analysis cancelled"));
    auto frame = (*dec)->next();
    if (!frame) return std::unexpected(frame.error());
    if (!*frame) break;
    const ImageView v = (*frame)->view();
    auto people = pose.detect(v);
    if (!people) return std::unexpected(people.error());
    // Upside-down people (hanging, flipping) are often found only on the turned image.
    if (deep) {
      std::vector<std::uint8_t> turned(v.rgb, v.rgb + static_cast<size_t>(v.width) * v.height * 3);
      for (size_t a = 0, b = turned.size() - 3; a < b; a += 3, b -= 3) std::swap_ranges(&turned[a], &turned[a] + 3, &turned[b]);
      auto upside = pose.detect({turned.data(), v.width, v.height});
      if (!upside) return std::unexpected(upside.error());
      FrameDetections inverted;  // the turned pass also re-finds upright people, as partial duplicate boxes
      for (const Pose2D& p : *upside)
        if (Pose2D r = rotate180(p, v.width, v.height); upside_down(r)) inverted.push_back(r);
      merge_detections(*people, inverted);
    }
    hist.push_back(luma_histogram(v));
    cache.times.push_back((*frame)->time_s);
    cache.frames.push_back(std::move(*people));
    if (cache.frames.size() == 1) {
      if (auto r = lift(cache.frames[0], v); !r) return std::unexpected(r.error());
    } else {
      held.push_back({std::vector<std::uint8_t>(v.rgb, v.rgb + static_cast<size_t>(v.width) * v.height * 3), v.width, v.height});
      if (held.size() == step)
        if (auto r = settle(); !r) return std::unexpected(r.error());
    }
    if (duration > 0) progress.fraction = static_cast<float>(std::min(0.99, (*frame)->time_s / duration));
  }
  if (!held.empty())
    if (auto r = settle(); !r) return std::unexpected(r.error());
  log(LogLevel::info, "3D on " + std::to_string(cache.frames.empty() ? 0 : lifted) + " of " +
                          std::to_string(cache.frames.size()) + " frames");
  cache.cuts = detect_cuts(hist);
  progress.fraction = 1.0f;
  return cache;
}

Result<std::vector<std::optional<Pose2D>>> session_track(const DetectionCache& cache, const SessionModel& session) {
  SubjectChoice choice{};
  if (session.subject) {
    choice = *session.subject;
  } else {
    auto pick = auto_subject(cache.frames);
    if (!pick) return std::unexpected(pick.error());
    choice = *pick;
  }
  return track_subject(cache.frames, choice, cache.cuts);
}

Result<SolvedClip> solve_session(const DetectionCache& cache, const SessionModel& session, const SolveHooks& hooks) {
  auto track = session_track(cache, session);
  if (!track) return std::unexpected(track.error());
  SolveSettings settings;
  settings.height_m = session.subject_height_m;
  settings.contact_overrides = session.contact_overrides;
  settings.full_body = session.full_body;
  settings.hold_deg = session.hold_deg;
  settings.refine = session.refine;
  settings.hooks = hooks;
  return solve_clip(cache.times, *track, cache.cuts, settings);
}

Result<Clip> bake_clip(const DetectionCache& cache, const SessionModel& session) {
  auto bake = bake_session(cache, session);
  if (!bake) return std::unexpected(bake.error());
  return std::move(bake->clip);
}

Result<Bake> bake_session(const DetectionCache& cache, const SessionModel& session, const SolveHooks& hooks) {
  auto solved = solve_session(cache, session, hooks);
  if (!solved) return std::unexpected(solved.error());
  const BodyAnim& anim = solved->anim;

  Clip clip;
  clip.bone_names.assign(kBoneNames.begin(), kBoneNames.end());
  clip.parents.assign(kBoneParents.begin(), kBoneParents.end());
  clip.offsets.assign(anim.skel.offsets.begin(), anim.skel.offsets.end());
  clip.rate_hz = anim.rate_hz;
  clip.start_s = anim.start_s;
  clip.root = anim.root;
  for (size_t f = 0; f < anim.local.size(); ++f) {
    clip.rotations.insert(clip.rotations.end(), anim.local[f].begin(), anim.local[f].end());
    clip.confidence.insert(clip.confidence.end(), anim.confidence[f].begin(), anim.confidence[f].end());
  }
  clip.contacts = solved->contacts;
  char height[32];
  auto [end, ec] = std::to_chars(height, height + sizeof(height), session.subject_height_m);
  char hold[32];
  auto [hold_end, hold_ec] = std::to_chars(hold, hold + sizeof(hold), session.hold_deg);
  clip.meta = "tool=chaos-engine 0.1\nsource_hash=" + cache.source_hash + "\nsubject_height=" +
              std::string(height, end) + "\nrate_hz=" + std::to_string(std::lround(anim.rate_hz)) + "\nsolver=phase2b\nbody=" +
              (session.full_body ? "full" : "visible") + "\nhold_deg=" + std::string(hold, hold_end) + "\nrefine=" + (session.refine ? "1" : "0") + "\n";
  return Bake{std::move(clip), std::move(solved->refine)};
}

namespace {

const Pose2D* match(const Pose2D& p, const FrameDetections& in) {
  const Pose2D* best = nullptr;
  float best_iou = 0.3f;
  for (const Pose2D& q : in)
    if (float v = iou(p.box, q.box); v > best_iou) best = &q, best_iou = v;
  return best;
}

}  // namespace

bool bundle_ok(const FrameDetections& key, std::span<const FrameDetections> inner, const FrameDetections& end, bool deep) {
  auto counted = [deep](const FrameDetections& f) {
    return std::count_if(f.begin(), f.end(), [deep](const Pose2D& p) { return wants_3d(p.box_score, deep); });
  };
  const auto people = counted(key);
  if (counted(end) != people) return false;
  for (size_t i = 0; i < inner.size(); ++i) {
    if (counted(inner[i]) != people) return false;
    const float u = static_cast<float>(i + 1) / static_cast<float>(inner.size() + 1);
    for (const Pose2D& k : key) {
      if (!wants_3d(k.box_score, deep)) continue;
      const Pose2D* e = match(k, end);
      const Pose2D* m = match(k, inner[i]);
      if (!e || !m) return false;
      float err = 0;  // worst joint: a mean would hide one flicking wrist
      int n = 0;
      for (int j = 0; j < kHalpeCount; ++j) {
        if (k.kp[j].score < 0.3f || e->kp[j].score < 0.3f || m->kp[j].score < 0.3f) continue;
        err = std::max(err, std::hypot(m->kp[j].x - (k.kp[j].x + (e->kp[j].x - k.kp[j].x) * u),
                          m->kp[j].y - (k.kp[j].y + (e->kp[j].y - k.kp[j].y) * u)));
        ++n;
      }
      if (n == 0 || err > kBundleTol * (m->box[3] - m->box[1])) return false;
    }
  }
  return true;
}

void fill_bundle(const FrameDetections& key, std::span<FrameDetections> inner, const FrameDetections& end) {
  for (size_t i = 0; i < inner.size(); ++i) {
    const float u = static_cast<float>(i + 1) / static_cast<float>(inner.size() + 1);
    for (Pose2D& m : inner[i]) {
      const Pose2D* k = match(m, key);
      const Pose2D* e = match(m, end);
      if (!k || !e || !k->has_3d || !e->has_3d) continue;
      for (int j = 0; j < kMhrKeypoints; ++j)
        m.kp3d[j] = {k->kp3d[j].x + (e->kp3d[j].x - k->kp3d[j].x) * u, k->kp3d[j].y + (e->kp3d[j].y - k->kp3d[j].y) * u,
                     k->kp3d[j].z + (e->kp3d[j].z - k->kp3d[j].z) * u};
      m.has_3d = true;
    }
  }
}

Result<DetectionCache> track_boxes(const std::filesystem::path& video, const DetectionCache& cache,
                                   std::span<const SubjectBox> keys, PoseEstimator& pose, BodyEstimator& body,
                                   Progress& progress) {
  progress.fraction = 0;
  DetectionCache out = cache;
  for (auto& f : out.frames)
    std::erase_if(f, [](const Pose2D& p) { return p.box_score == kDrawnBoxScore; });
  if (keys.empty()) return out;
  auto dec = VideoDecoder::open(video);
  if (!dec) return std::unexpected(dec.error());
  const std::uint32_t last = std::min<std::uint32_t>(keys.back().frame, static_cast<std::uint32_t>(out.frames.size()) - 1);
  for (std::uint32_t i = 0; i <= last; ++i) {
    if (progress.cancel) return std::unexpected(make_error(Errc::cancelled, "box tracking cancelled"));
    auto frame = (*dec)->next();
    if (!frame) return std::unexpected(frame.error());
    if (!*frame) break;
    const auto box = box_at(keys, i);
    if (!box) continue;
    auto p = pose.pose_in_box((*frame)->view(), *box);
    if (!p) return std::unexpected(p.error());
    auto b = body.estimate((*frame)->view(), *box);
    if (!b) return std::unexpected(b.error());
    p->box_score = kDrawnBoxScore;
    p->has_3d = true;
    p->kp3d = b->kp;
    out.frames[i].insert(out.frames[i].begin(), *p);
    progress.fraction = static_cast<float>(i + 1) / static_cast<float>(last + 1);
  }
  progress.fraction = 1.0f;
  return out;
}

std::string still_subject_warning(const DetectionCache& cache, const SessionModel& session) {
  const bool crowd = std::any_of(cache.frames.begin(), cache.frames.end(), [](const auto& f) { return f.size() > 1; });
  if (!crowd) return {};
  auto choice = session.subject ? Result<SubjectChoice>(*session.subject) : auto_subject(cache.frames);
  if (!choice) return {};
  auto track = track_subject(cache.frames, *choice, cache.cuts);
  if (!track) return {};
  // Image space: 3D root travel is dominated by depth noise for a static figure.
  float lo_x = 1e9f, hi_x = -1e9f, lo_y = 1e9f, hi_y = -1e9f, height = 0;
  for (const auto& p : *track) {
    if (!p) continue;
    const float cx = (p->box[0] + p->box[2]) / 2, cy = (p->box[1] + p->box[3]) / 2;
    lo_x = std::min(lo_x, cx), hi_x = std::max(hi_x, cx), lo_y = std::min(lo_y, cy), hi_y = std::max(hi_y, cy);
    height = std::max(height, p->box[3] - p->box[1]);
  }
  if (height <= 0 || std::max(hi_x - lo_x, hi_y - lo_y) >= 0.25f * height) return {};
  return "the subject hardly moves: pick another person or draw a box around the performer";
}

Result<std::optional<RigMotion>> bake_rig(const Clip& canonical, const SessionModel& session) {
  if (session.rig_path.empty()) return std::optional<RigMotion>{};
  auto rig = load_fbx(session.rig_path);
  if (!rig) return std::unexpected(rig.error());
  auto map = apply_fixes(map_bones(*rig), *rig, session.bone_fixes);
  if (!map) return std::unexpected(map.error());
  auto clip = retarget(canonical, *rig, *map);
  if (!clip) return std::unexpected(clip.error());
  return std::optional<RigMotion>{RigMotion{std::move(*clip), {map->rig_bone.begin(), map->rig_bone.end()}}};
}

}  // namespace chaos
