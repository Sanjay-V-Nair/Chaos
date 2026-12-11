#include "project/analyze.h"

#include "media/shot_cuts.h"
#include "media/video_decoder.h"
#include "pose2d/subject_track.h"
#include "solve/solve_clip.h"

#include <algorithm>
#include <charconv>
#include <cmath>

namespace chaos {

Result<DetectionCache> analyze_video(const std::filesystem::path& video, const std::string& source_hash,
                                     PoseEstimator& pose, BodyEstimator& body, Progress& progress) {
  progress.fraction = 0;
  auto dec = VideoDecoder::open(video);
  if (!dec) return std::unexpected(dec.error());
  const double duration = (*dec)->info().duration_s;

  DetectionCache cache{source_hash, {}, {}, {}};
  std::vector<std::array<float, kLumaBins>> hist;
  for (;;) {
    if (progress.cancel) return std::unexpected(make_error(Errc::cancelled, "analysis cancelled"));
    auto frame = (*dec)->next();
    if (!frame) return std::unexpected(frame.error());
    if (!*frame) break;
    auto people = pose.detect((*frame)->view());
    if (!people) return std::unexpected(people.error());
    // Upside-down people (hanging, flipping) are often found only on the turned image.
    const ImageView v = (*frame)->view();
    std::vector<std::uint8_t> turned(v.rgb, v.rgb + static_cast<size_t>(v.width) * v.height * 3);
    for (size_t a = 0, b = turned.size() - 3; a < b; a += 3, b -= 3) std::swap_ranges(&turned[a], &turned[a] + 3, &turned[b]);
    auto upside = pose.detect({turned.data(), v.width, v.height});
    if (!upside) return std::unexpected(upside.error());
    FrameDetections inverted;  // the turned pass also re-finds upright people, as partial duplicate boxes
    for (const Pose2D& p : *upside)
      if (Pose2D r = rotate180(p, v.width, v.height); upside_down(r)) inverted.push_back(r);
    merge_detections(*people, inverted);
    for (Pose2D& p : *people) {
      if (progress.cancel) return std::unexpected(make_error(Errc::cancelled, "analysis cancelled"));
      auto b = body.estimate((*frame)->view(), p.box);
      if (!b) return std::unexpected(b.error());
      p.kp3d = b->kp;
      p.has_3d = true;
    }
    hist.push_back(luma_histogram((*frame)->view()));
    cache.times.push_back((*frame)->time_s);
    cache.frames.push_back(std::move(*people));
    if (duration > 0) progress.fraction = static_cast<float>(std::min(0.99, (*frame)->time_s / duration));
  }
  cache.cuts = detect_cuts(hist);
  progress.fraction = 1.0f;
  return cache;
}

Result<SolvedClip> solve_session(const DetectionCache& cache, const SessionModel& session) {
  SubjectChoice choice{};
  if (session.subject) {
    choice = *session.subject;
  } else {
    auto pick = auto_subject(cache.frames);
    if (!pick) return std::unexpected(pick.error());
    choice = *pick;
  }
  auto track = track_subject(cache.frames, choice, cache.cuts);
  if (!track) return std::unexpected(track.error());
  SolveSettings settings;
  settings.height_m = session.subject_height_m;
  settings.contact_overrides = session.contact_overrides;
  settings.full_body = session.full_body;
  return solve_clip(cache.times, *track, cache.cuts, settings);
}

Result<ClipV0> bake_clip(const DetectionCache& cache, const SessionModel& session) {
  auto solved = solve_session(cache, session);
  if (!solved) return std::unexpected(solved.error());
  const BodyAnim& anim = solved->anim;

  ClipV0 clip;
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
  clip.meta = "tool=chaos-engine 0.1\nsource_hash=" + cache.source_hash + "\nsubject_height=" +
              std::string(height, end) + "\nrate_hz=" + std::to_string(std::lround(anim.rate_hz)) + "\nsolver=phase2b\nbody=" +
              (session.full_body ? "full" : "visible") + "\n";
  return clip;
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

}  // namespace chaos
