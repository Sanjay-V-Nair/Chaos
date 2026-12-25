#include "project/score_session.h"
#include "../rig/rig_builders.h"
#include "project/analyze.h"
#include "rig/retarget.h"
#include "synthetic_project.h"

#include <catch2/catch_test_macros.hpp>

using namespace chaos;

TEST_CASE("score_clip scores a solved walk") {
  const auto cache = test::synthetic_cache(2);
  const SessionModel s;
  const auto clip = bake_clip(cache, s);
  REQUIRE(clip);
  const auto scores = score_clip(cache, s, *clip, nullptr);
  REQUIRE(scores);
  CHECK(scores->video.size() == clip->frames());
  CHECK(scores->rig.empty());
  CHECK(mean_match(scores->video) > 70);
}

TEST_CASE("score_clip scores the rig, whatever its size") {
  const auto cache = test::synthetic_cache(2);
  const SessionModel s;
  const auto clip = bake_clip(cache, s);
  REQUIRE(clip);
  Rig rig = test::canonical_rig(test::kMixamo);
  for (Vec3& t : rig.bind_t) t = t * 3;
  const BoneMap map = map_bones(rig);
  auto on_rig = retarget(*clip, rig, map);
  REQUIRE(on_rig);
  const RigMotion motion{std::move(*on_rig), {map.rig_bone.begin(), map.rig_bone.end()}};
  const auto scores = score_clip(cache, s, *clip, &motion);
  REQUIRE(scores);
  REQUIRE(scores->rig.size() == clip->frames());
  for (size_t f = 0; f < scores->rig.size(); ++f) CHECK(scores->rig[f].has_value() == scores->video[f].has_value());
  CHECK(mean_match(scores->rig) > 70);
}

TEST_CASE("score_clip says when there is too little to find the camera") {
  const auto cache = test::synthetic_cache(2.0 / 30);
  const SessionModel s;
  const auto clip = bake_clip(cache, s);
  REQUIRE(clip);
  const auto scores = score_clip(cache, s, *clip, nullptr);
  REQUIRE_FALSE(scores);
  CHECK(scores.error().message == "too few points to find the camera");
}

TEST_CASE("a refined bake is deterministic, and refine off only adds a meta line") {
  const auto cache = test::synthetic_cache(1);
  SessionModel s;
  const auto off = bake_session(cache, s);
  REQUIRE(off);
  CHECK(off->refine.shots == 0);
  CHECK(off->clip.meta.ends_with("refine=0\n"));
  s.refine = true;
  const auto a = bake_session(cache, s), b = bake_session(cache, s);
  REQUIRE(a);
  REQUIRE(b);
  CHECK(a->clip == b->clip);
  CHECK(a->refine.shots == 1);
  CHECK(a->clip.meta.ends_with("refine=1\n"));
}
