#pragma once

// Rigs built in code for tests: the canonical anthropometric T-pose under other naming conventions, plus extras.

#include "codec/clip.h"
#include "fbx_text.h"
#include "rig/rig.h"
#include "solve/skeleton.h"

#include <array>
#include <cmath>
#include <string>

namespace chaos::test {

inline const std::array<std::string, kBoneCount> kMixamo{
    "mixamorig:Hips", "mixamorig:Spine", "mixamorig:Spine1", "mixamorig:Spine2", "mixamorig:Neck", "mixamorig:Head",
    "mixamorig:LeftShoulder", "mixamorig:LeftArm", "mixamorig:LeftForeArm", "mixamorig:LeftHand",
    "mixamorig:RightShoulder", "mixamorig:RightArm", "mixamorig:RightForeArm", "mixamorig:RightHand",
    "mixamorig:LeftUpLeg", "mixamorig:LeftLeg", "mixamorig:LeftFoot", "mixamorig:LeftToeBase",
    "mixamorig:RightUpLeg", "mixamorig:RightLeg", "mixamorig:RightFoot", "mixamorig:RightToeBase"};

inline const std::array<std::string, kBoneCount> kBip01{
    "Bip01 Pelvis", "Bip01 Spine", "Bip01 Spine1", "Bip01 Spine2", "Bip01 Neck", "Bip01 Head",
    "Bip01 L Clavicle", "Bip01 L UpperArm", "Bip01 L Forearm", "Bip01 L Hand",
    "Bip01 R Clavicle", "Bip01 R UpperArm", "Bip01 R Forearm", "Bip01 R Hand",
    "Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot", "Bip01 L Toe0",
    "Bip01 R Thigh", "Bip01 R Calf", "Bip01 R Foot", "Bip01 R Toe0"};

// The canonical T-pose (1.75 m) with the given names and identity bind rotations.
inline Rig canonical_rig(const std::array<std::string, kBoneCount>& names) {
  const Skeleton s = anthropometric_skeleton(1.75f);
  Rig r;
  for (int b = 0; b < kBoneCount; ++b) {
    r.names.push_back(names[static_cast<std::size_t>(b)]);
    r.parents.push_back(kBoneParents[static_cast<std::size_t>(b)]);
    r.bind_t.push_back(s.offsets[static_cast<std::size_t>(b)]);
    r.bind_r.push_back(Quat{});
  }
  return r;
}

inline std::array<std::string, kBoneCount> unity_names() {
  std::array<std::string, kBoneCount> n;
  for (int b = 0; b < kBoneCount; ++b) n[static_cast<std::size_t>(b)] = std::string(kBoneNames[static_cast<std::size_t>(b)]);
  return n;
}

inline std::array<std::string, kBoneCount> joint_names() {
  std::array<std::string, kBoneCount> n;
  for (int b = 0; b < kBoneCount; ++b) n[static_cast<std::size_t>(b)] = "joint" + std::to_string(b + 1);
  return n;
}

// Appends a bone under `parent`; returns its index.
inline int add_bone(Rig& r, std::string name, int parent, Vec3 t) {
  r.names.push_back(std::move(name));
  r.parents.push_back(static_cast<std::int16_t>(parent));
  r.bind_t.push_back(t);
  r.bind_r.push_back(Quat{});
  return static_cast<int>(r.names.size()) - 1;
}

// A canonical clip: the 1.75 m T-pose with every bone swinging about a bone-specific axis.
inline Clip canonical_clip(std::size_t frames, bool posed = true) {
  const Skeleton s = anthropometric_skeleton(1.75f);
  Clip c;
  for (int b = 0; b < kBoneCount; ++b) {
    c.bone_names.emplace_back(kBoneNames[static_cast<std::size_t>(b)]);
    c.parents.push_back(kBoneParents[static_cast<std::size_t>(b)]);
    c.offsets.push_back(s.offsets[static_cast<std::size_t>(b)]);
  }
  c.rate_hz = 30;
  for (std::size_t f = 0; f < frames; ++f) {
    const float t = static_cast<float>(f) * 0.37f;
    c.root.push_back(s.offsets[Hips] + Vec3{0.1f * t, 0, 0.2f * t});
    for (int b = 0; b < kBoneCount; ++b) {
      const float k = static_cast<float>(b);
      c.rotations.push_back(posed ? axis_angle(normalize(Vec3{std::sin(k), std::cos(2 * k), 0.5f}), 0.8f * std::sin(t + k)) : Quat{});
      c.confidence.push_back(0.5f);
    }
    c.contacts.push_back(0);
  }
  return c;
}

// The canonical T-pose as Mixamo-named FBX nodes, in centimetres.
inline std::vector<FbxNode> mixamo_fbx_nodes() {
  const Rig r = canonical_rig(kMixamo);
  std::vector<FbxNode> n;
  for (std::size_t b = 0; b < r.names.size(); ++b) n.push_back({r.names[b], r.parents[b], r.bind_t[b] * 100.0f});
  return n;
}

}  // namespace chaos::test
