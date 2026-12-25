#pragma once

// A project whose cached analysis is a synthetic walk, so tests need no network run.

#include "../solve/synthetic_motion.h"
#include "project/project.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>

namespace chaos::test {

inline DetectionCache synthetic_cache(double seconds, float noise_px = 1) {
  auto m = make_motion(Motion::walk_in_place, seconds, 1.75f, noise_px, 3);
  make_perspective(m, {1500, 640, 480}, noise_px, 4);
  DetectionCache c;
  c.times = m.times;
  for (const auto& p : m.track) c.frames.push_back({*p});
  return c;
}

// `dir` is replaced. The source is only hashed, never decoded.
inline void make_synthetic_project(const std::filesystem::path& dir, const std::filesystem::path& source, DetectionCache cache) {
  std::filesystem::remove_all(dir);
  auto p = Project::create(dir, source);
  REQUIRE(p);
  cache.source_hash = (*p)->source_hash();
  REQUIRE((*p)->store_detections(cache));
  REQUIRE((*p)->save());
}

}  // namespace chaos::test
