#pragma once

// Scores of a baked clip, and of the user's rig, against the project's video.

#include "codec/clip_codec.h"
#include "pose2d/detections_io.h"
#include "project/session.h"
#include "solve/score.h"

namespace chaos {

// clip: bake_clip's result for this cache and session. rig: its retarget, or null. The camera failure of a clip with
// too few seen joints is returned as is.
Result<ClipScores> score_clip(const DetectionCache& cache, const SessionModel& session, const Clip& clip,
                              const RigMotion* rig);

}  // namespace chaos
