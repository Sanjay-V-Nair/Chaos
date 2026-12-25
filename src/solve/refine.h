#pragma once

// Refine (phase 4c design): moves joint angles and the root so the pose lands on the 2D joints seen in the video,
// with Levenberg–Marquardt (Ceres).

#include "core/error.h"
#include "solve/camera.h"
#include "solve/contact_types.h"
#include "solve/rotations.h"

#include <atomic>
#include <span>
#include <vector>

namespace chaos {

// Lets a long solve report progress and be stopped from another thread. Progress runs from `from` to `to`.
struct SolveHooks {
  const std::atomic<bool>* cancel = nullptr;
  std::atomic<float>* fraction = nullptr;
  float from = 0, to = 1;
};

struct FrameRange {
  std::size_t first, last;  // inclusive
  std::size_t size() const { return last - first + 1; }
};

inline constexpr std::size_t kPieceFrames = 300, kPieceOverlap = 30;  // bounds memory: about 400 MB per piece

// The shot itself up to kPieceFrames, else consecutive pieces that share kPieceOverlap frames.
std::vector<FrameRange> refine_pieces(FrameRange shot);

// The shot's frames refined (piece by piece, overlaps blended), with joint limits applied; feet are close to their
// contacts but not locked. contacts and views are per frame of anim. Errc::cancelled on cancel; Errc::invalid_argument
// when no frame shows the subject or the solver fails.
Result<BodyAnim> refine_shot(const BodyAnim& anim, const Contacts& contacts, const Camera& cam,
                             std::span<const FrameView> views, FrameRange shot, const SolveHooks& hooks = {});

}  // namespace chaos
