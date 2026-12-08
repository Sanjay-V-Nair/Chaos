#include "project/analyze.h"

#include "media/video_decoder.h"
#include "pose2d/subject_track.h"
#include "solve/naive_lift.h"

#include <algorithm>
#include <charconv>

namespace chaos {

Result<DetectionCache> analyze_video(const std::filesystem::path& video, const std::string& source_hash,
                                     PoseEstimator& pose, Progress& progress) {
  progress.fraction = 0;
  auto dec = VideoDecoder::open(video);
  if (!dec) return std::unexpected(dec.error());
  const double duration = (*dec)->info().duration_s;

  DetectionCache cache{source_hash, {}, {}};
  for (;;) {
    if (progress.cancel) return std::unexpected(make_error(Errc::cancelled, "analysis cancelled"));
    auto frame = (*dec)->next();
    if (!frame) return std::unexpected(frame.error());
    if (!*frame) break;
    auto people = pose.detect((*frame)->view());
    if (!people) return std::unexpected(people.error());
    cache.times.push_back((*frame)->time_s);
    cache.frames.push_back(std::move(*people));
    if (duration > 0) progress.fraction = static_cast<float>(std::min(0.99, (*frame)->time_s / duration));
  }
  progress.fraction = 1.0f;
  return cache;
}

Result<ClipV0> bake_clip(const DetectionCache& cache, const SessionModel& session) {
  SubjectChoice choice{};
  if (session.subject) {
    choice = *session.subject;
  } else {
    auto pick = auto_subject(cache.frames);
    if (!pick) return std::unexpected(pick.error());
    choice = *pick;
  }
  auto track = track_subject(cache.frames, choice);
  if (!track) return std::unexpected(track.error());
  auto lifted = naive_lift(cache.times, *track, session.subject_height_m);
  if (!lifted) return std::unexpected(lifted.error());

  ClipV0 clip;
  clip.joint_names.assign(kHalpeNames.begin(), kHalpeNames.end());
  clip.parents.assign(kHalpeParents.begin(), kHalpeParents.end());
  clip.times = lifted->times;
  clip.positions.reserve(lifted->joints.size() * kHalpeCount * 3);
  clip.confidence.reserve(lifted->joints.size() * kHalpeCount);
  for (size_t f = 0; f < lifted->joints.size(); ++f) {
    for (int j = 0; j < kHalpeCount; ++j) {
      const Vec3& v = lifted->joints[f][j];
      clip.positions.insert(clip.positions.end(), {v.x, v.y, v.z});
      clip.confidence.push_back(lifted->confidence[f][j]);
    }
  }
  char height[32];
  auto [end, ec] = std::to_chars(height, height + sizeof(height), session.subject_height_m);
  clip.meta = "tool=chaos-engine 0.1\nsource_hash=" + cache.source_hash + "\nsubject_height=" +
              std::string(height, end) + "\n";
  return clip;
}

}  // namespace chaos
