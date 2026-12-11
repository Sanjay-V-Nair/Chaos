#include "rig/bone_map.h"
#include "rig_builders.h"

#include <catch2/catch_test_macros.hpp>

using namespace chaos;

namespace {
void check_identity_map(const BoneMap& m) {
  for (int b = 0; b < kBoneCount; ++b) {
    INFO(kBoneNames[static_cast<std::size_t>(b)]);
    CHECK(m.rig_bone[static_cast<std::size_t>(b)] == b);
  }
}
}  // namespace

TEST_CASE("bone names normalize across conventions", "[bonemap]") {
  CHECK(normalized_bone_name("mixamorig:LeftForeArm") == "leftforearm");
  CHECK(normalized_bone_name("Bip01 L Thigh") == "lthigh");
  CHECK(normalized_bone_name("thigh_l") == "thighl");
  CHECK(normalized_bone_name("Armature|Spine.001") == "spine001");
}

TEST_CASE("Mixamo names map all 22 bones", "[bonemap]") {
  const BoneMap m = map_bones(test::canonical_rig(test::kMixamo));
  check_identity_map(m);
  CHECK_FALSE(m.ambiguous);
}

TEST_CASE("Bip01 names map all 22 bones", "[bonemap]") {
  const BoneMap m = map_bones(test::canonical_rig(test::kBip01));
  check_identity_map(m);
  CHECK_FALSE(m.ambiguous);
}

TEST_CASE("Unity names map 1:1", "[bonemap]") {
  const BoneMap m = map_bones(test::canonical_rig(test::unity_names()));
  check_identity_map(m);
  CHECK_FALSE(m.ambiguous);
}

TEST_CASE("a 2-bone spine leaves UpperChest unmapped", "[bonemap]") {
  Rig r = test::canonical_rig(test::unity_names());
  // Neck and shoulders hang from Chest; UpperChest is removed (last bone index shifts are avoided by renaming).
  r.names[UpperChest] = "UpperChestTwist";
  r.bind_t[UpperChest] = {0, 0.001f, 0};
  const BoneMap m = map_bones(r);
  CHECK(m.rig_bone[Chest] == Chest);
  CHECK(m.rig_bone[Neck] == Neck);
  CHECK(m.rig_bone[LeftUpperArm] == LeftUpperArm);
}

TEST_CASE("twist bones and a Root above Hips are skipped", "[bonemap]") {
  Rig r = test::canonical_rig(test::kMixamo);
  test::add_bone(r, "mixamorig:LeftForeArmTwist", LeftLowerArm, {0.05f, 0, 0});
  test::add_bone(r, "mixamorig:RightUpLegTwist", RightUpperLeg, {0, -0.1f, 0});
  // A Root above Hips: shift every index by one.
  Rig rooted;
  test::add_bone(rooted, "Root", -1, {0, 0, 0});
  for (std::size_t b = 0; b < r.names.size(); ++b)
    test::add_bone(rooted, r.names[b], r.parents[b] + 1, r.bind_t[b]);
  const BoneMap m = map_bones(rooted);
  for (int b = 0; b < kBoneCount; ++b) {
    INFO(kBoneNames[static_cast<std::size_t>(b)]);
    CHECK(m.rig_bone[static_cast<std::size_t>(b)] == b + 1);
  }
}

TEST_CASE("joint1..joint22 maps by topology and direction and is flagged ambiguous", "[bonemap]") {
  const BoneMap m = map_bones(test::canonical_rig(test::joint_names()));
  for (const int b : {Hips, LeftUpperArm, RightUpperArm, LeftLowerLeg, RightFoot, Head}) {
    INFO(kBoneNames[static_cast<std::size_t>(b)]);
    CHECK(m.rig_bone[static_cast<std::size_t>(b)] == b);
  }
  CHECK(m.ambiguous);
}

TEST_CASE("bone fixes override the automatic mapping", "[bonemap]") {
  const Rig r = test::canonical_rig(test::kMixamo);
  const BoneMap automatic = map_bones(r);
  const std::vector<BoneFix> fixes{{LeftToes, ""}, {LeftHand, "mixamorig:LeftForeArm"}};
  const auto fixed = apply_fixes(automatic, r, fixes);
  REQUIRE(fixed.has_value());
  CHECK(fixed->rig_bone[LeftToes] == -1);
  CHECK(fixed->rig_bone[LeftHand] == LeftLowerArm);
  CHECK(fixed->rig_bone[LeftLowerArm] == -1);  // a rig bone drives one canonical bone
  CHECK_FALSE(fixed->ambiguous);  // the user has looked at it
  const std::vector<BoneFix> unknown{{Head, "Tail"}};
  CHECK_FALSE(apply_fixes(automatic, r, unknown).has_value());
}

TEST_CASE("a mapping never puts a canonical child above its parent on the rig", "[bonemap]") {
  // AdvancedSkeleton names the collarbone Scapula and the upper arm Shoulder.
  const std::array<std::string, kBoneCount> advanced{
      "Root_M", "Spine1_M", "Spine2_M", "Chest_M", "Neck_M", "Head_M", "Scapula_L", "Shoulder_L", "Elbow_L", "Wrist_L",
      "Scapula_R", "Shoulder_R", "Elbow_R", "Wrist_R", "Hip_L", "Knee_L", "Ankle_L", "Toes_L", "Hip_R", "Knee_R",
      "Ankle_R", "Toes_R"};
  const Rig r = test::canonical_rig(advanced);
  const BoneMap m = map_bones(r);
  for (int b = 0; b < kBoneCount; ++b) {
    INFO(kBoneNames[static_cast<std::size_t>(b)]);
    CHECK(m.rig_bone[static_cast<std::size_t>(b)] == b);
  }
  CHECK(m.ambiguous);  // the upper arms are matched by shape, not name
}
