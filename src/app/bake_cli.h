#pragma once

#include "pose2d/pose_estimator.h"

namespace chaos {

// chaos_app --bake <video> <project_dir> <out.chaos> [--subject <index>] [--height <m>]
// Creates or opens the project, reuses fresh cached detections (else analyses), applies the
// options as session commands, bakes, writes, reads back. Returns the process exit code.
int run_bake(int argc, char** argv, const PoseModelPaths& models);

// chaos_app --eval <video> <project_dir> [--height <m>]
// Like --bake without writing a clip: solves the session and prints
// "frames: F skate_cm: X flips: N jitter_p95_deg: J". Returns the process exit code.
int run_eval(int argc, char** argv, const PoseModelPaths& models);

}  // namespace chaos
