#include "project/score_session.h"

#include "codec/error_metric.h"
#include "project/analyze.h"

namespace chaos {
namespace {

// Canonical joints of a clip whose bone map[c] plays canonical bone c (-1 = none).
std::vector<PosedFrame> posed_frames(const Clip& clip, std::span<const std::int16_t> map) {
  const size_t bones = clip.parents.size();
  std::vector<PosedFrame> out(clip.frames());
  for (size_t f = 0; f < out.size(); ++f) {
    const auto world = object_space(clip.parents, clip.offsets, clip.root[f], std::span(clip.rotations).subspan(f * bones, bones));
    for (size_t c = 0; c < kBoneCount; ++c) {
      if (map[c] < 0) continue;
      out[f].joints[c] = world[static_cast<size_t>(map[c])].t;
      out[f].mapped[c] = true;
    }
  }
  return out;
}

// Subject size over rig size, from the arm and leg bones both have.
float metres_per_unit(const PosedFrame& subject, const PosedFrame& rig) {
  float a = 0, b = 0;
  for (int c : {LeftLowerArm, LeftHand, RightLowerArm, RightHand, LeftLowerLeg, LeftFoot, RightLowerLeg, RightFoot}) {
    const int p = kBoneParents[c];
    if (!rig.mapped[c] || !rig.mapped[p]) continue;
    a += length(subject.joints[c] - subject.joints[p]);
    b += length(rig.joints[c] - rig.joints[p]);
  }
  return b > 0 ? a / b : 1;
}

}  // namespace

Result<ClipScores> score_clip(const DetectionCache& cache, const SessionModel& session, const Clip& clip,
                              const RigMotion* rig) {
  if (clip.parents.size() != kBoneCount) return std::unexpected(make_error(Errc::invalid_argument, "the clip is not on the canonical skeleton"));
  const auto track = session_track(cache, session);
  if (!track) return std::unexpected(track.error());
  const auto cam = fit_camera(*track);
  if (!cam) return std::unexpected(cam.error());
  const ClipTiming timing{clip.rate_hz, clip.start_s, clip.frames()};
  const auto views = observe(cache.times, *track, cache.cuts, timing);
  const auto cuts = baked_cuts(cache.times, cache.cuts, timing);
  std::array<std::int16_t, kBoneCount> identity{};
  for (int c = 0; c < kBoneCount; ++c) identity[c] = static_cast<std::int16_t>(c);
  const auto subject = posed_frames(clip, identity);
  ClipScores out{score_video(subject, clip.contacts, cuts, *cam, views), {}};
  if (rig && rig->map.size() == kBoneCount && rig->clip.frames() == clip.frames() && !subject.empty()) {
    const auto on_rig = posed_frames(rig->clip, rig->map);
    out.rig = score_rig(on_rig, metres_per_unit(subject[0], on_rig[0]), clip.contacts, cuts, *cam, views);
  }
  return out;
}

}  // namespace chaos
