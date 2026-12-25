#include "project/tune.h"

#include "project/analyze.h"

#include <optional>

namespace chaos {

float tune_cost(float err_pct, const SolveMetrics& m) {
  return err_pct + 0.5f * m.jitter_p95_deg + 0.5f * 100 * m.foot_skate_m + static_cast<float>(m.flips);
}

Result<float> best_hold(std::span<const float> grid, float current, const std::function<Result<float>(float)>& cost) {
  std::vector<float> values{current};
  for (float v : grid)
    if (v != current) values.push_back(v);
  std::optional<float> best;
  float best_cost = 0;
  Error why{};
  for (float v : values) {
    const auto c = cost(v);
    if (!c && c.error().code == Errc::cancelled) return std::unexpected(c.error());
    if (!c) why = c.error();
    else if (!best || *c < best_cost) best = v, best_cost = *c;
  }
  if (!best) return std::unexpected(why);
  return *best;
}

Result<float> tune_hold(const DetectionCache& cache, const SessionModel& session, const SolveHooks& hooks) {
  const auto track = session_track(cache, session);
  if (!track) return std::unexpected(track.error());
  const auto cam = fit_camera(*track);
  if (!cam) return std::unexpected(cam.error());
  int tried = 0;
  return best_hold(kHoldGrid, session.hold_deg, [&](float hold) -> Result<float> {
    if (hooks.cancel && *hooks.cancel) return std::unexpected(make_error(Errc::cancelled, "auto-tune cancelled"));
    if (hooks.fraction) *hooks.fraction = static_cast<float>(tried++) / (kHoldGrid.size() + 1);
    SessionModel s = session;
    s.hold_deg = hold;
    const auto solved = solve_session(cache, s, {hooks.cancel});
    if (!solved) return std::unexpected(solved.error());
    const BodyAnim& a = solved->anim;
    const auto views = observe(cache.times, *track, cache.cuts, {a.rate_hz, a.start_s, a.local.size()});
    return tune_cost(median_error_pct(a, *cam, views), measure(*solved));
  });
}

}  // namespace chaos
