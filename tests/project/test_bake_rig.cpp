#include "../rig/rig_builders.h"
#include "core/file_io.h"
#include "project/analyze.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>

using namespace chaos;

namespace {
std::filesystem::path write_rig() {
  const auto path = std::filesystem::temp_directory_path() / "chaos_test_mixamo.fbx";
  const std::string text = test::fbx_text(test::mixamo_fbx_nodes());
  REQUIRE(write_file_atomic(path, std::span(reinterpret_cast<const std::byte*>(text.data()), text.size())).has_value());
  return path;
}
}  // namespace

TEST_CASE("bake_rig retargets onto the session's rig", "[analyze]") {
  SessionModel s;
  const Clip canon = test::canonical_clip(10);
  CHECK_FALSE(bake_rig(canon, s).value().has_value());  // no rig

  s.rig_path = write_rig().string();
  const auto rig = bake_rig(canon, s);
  REQUIRE(rig.has_value());
  REQUIRE(rig->has_value());
  CHECK((*rig)->clip.frames() == 10);
  int mapped = 0;
  for (std::int16_t m : (*rig)->map) mapped += m >= 0;
  CHECK(mapped == kBoneCount);

  s.bone_fixes.push_back({LeftToes, ""});
  CHECK(bake_rig(canon, s).value()->map[LeftToes] == -1);
  s.bone_fixes.push_back({Head, "no such bone"});
  CHECK_FALSE(bake_rig(canon, s).has_value());
}
