#pragma once

// Auto-tune (phase 4c design): tries Hold still values on the cached analysis and picks the best.

#include "pose2d/detections_io.h"
#include "project/session.h"
#include "solve/solve_clip.h"

#include <array>
#include <functional>
#include <span>

namespace chaos {

inline constexpr std::array<float, 8> kHoldGrid{0, 2, 4, 6, 8, 10, 14, 20};

// Lower is better: 2D error % + 0.5 per degree of jitter p95 + 0.5 per cm of foot skate + 1 per flip.
float tune_cost(float err_pct, const SolveMetrics& m);

// The value with the lowest cost among `current`, tried first, and the grid. Only a strictly lower cost replaces the
// best so far, so a tie keeps the user's value. Values that fail are skipped; fails when all do, or on Errc::cancelled.
Result<float> best_hold(std::span<const float> grid, float current, const std::function<Result<float>(float)>& cost);

// best_hold over kHoldGrid, each value solved with the session's other settings.
Result<float> tune_hold(const DetectionCache& cache, const SessionModel& session, const SolveHooks& hooks);

}  // namespace chaos
