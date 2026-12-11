#include "solve/skeleton.h"

namespace chaos {

const std::array<std::string_view, kBoneCount> kBoneNames{
    "Hips",          "Spine",         "Chest",         "UpperChest",    "Neck",         "Head",
    "LeftShoulder",  "LeftUpperArm",  "LeftLowerArm",  "LeftHand",      "RightShoulder", "RightUpperArm",
    "RightLowerArm", "RightHand",     "LeftUpperLeg",  "LeftLowerLeg",  "LeftFoot",     "LeftToes",
    "RightUpperLeg", "RightLowerLeg", "RightFoot",     "RightToes"};

const std::array<std::int16_t, kBoneCount> kBoneParents{
    -1, Hips, Spine, Chest, UpperChest, Neck,
    UpperChest, LeftShoulder, LeftUpperArm, LeftLowerArm,
    UpperChest, RightShoulder, RightUpperArm, RightLowerArm,
    Hips, LeftUpperLeg, LeftLowerLeg, LeftFoot,
    Hips, RightUpperLeg, RightLowerLeg, RightFoot};

const std::array<std::int16_t, kBoneCount> kBoneFromHalpe{
    19, -1, -1, -1, 18, 17,
    18, 5, 7, 9,
    18, 6, 8, 10,
    11, 13, 15, 20,
    12, 14, 16, 21};

Skeleton anthropometric_skeleton(float h) {
  constexpr float kTrunk = 0.288f;  // hip centre to neck
  Skeleton s{};
  auto& o = s.offsets;
  o[Hips] = {0, 0.530f * h, 0};
  o[Spine] = {0, 0.25f * kTrunk * h, 0};
  o[Chest] = {0, 0.30f * kTrunk * h, 0};
  o[UpperChest] = {0, 0.25f * kTrunk * h, 0};
  o[Neck] = {0, 0.20f * kTrunk * h, 0};
  o[Head] = {0, 0.052f * h, 0};
  for (float side : {1.0f, -1.0f}) {
    const bool left = side > 0;
    // Shoulders start at neck height so the arms hang from 0.818H.
    o[left ? LeftShoulder : RightShoulder] = {side * 0.020f * h, 0.20f * kTrunk * h, 0};
    o[left ? LeftUpperArm : RightUpperArm] = {side * 0.109f * h, 0, 0};
    o[left ? LeftLowerArm : RightLowerArm] = {side * 0.186f * h, 0, 0};
    o[left ? LeftHand : RightHand] = {side * 0.146f * h, 0, 0};
    o[left ? LeftUpperLeg : RightUpperLeg] = {side * 0.0955f * h, 0, 0};
    o[left ? LeftLowerLeg : RightLowerLeg] = {0, -0.245f * h, 0};
    o[left ? LeftFoot : RightFoot] = {0, -0.246f * h, 0};
    o[left ? LeftToes : RightToes] = {0, -kAnkleHeightFraction * h, 0.130f * h};
  }
  return s;
}

}  // namespace chaos
