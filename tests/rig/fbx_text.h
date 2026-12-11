#pragma once

// Builds small ASCII FBX 7.4 files for tests: a list of nodes (LimbNode bones or Null nodes) with local
// translations, optional scale, under a chosen up axis and unit.

#include "core/math.h"

#include <cstddef>
#include <cstdio>
#include <span>
#include <string>
#include <vector>

namespace chaos::test {

struct FbxNode {
  std::string name;
  int parent = -1;  // index into the node list, −1 = scene root
  Vec3 t{};         // local translation, file units
  Vec3 scale{1, 1, 1};
  bool bone = true;  // false: a Null node
  Vec3 r{};          // local rotation, Euler XYZ degrees
};

// up_axis 1 = Y up, 2 = Z up; unit_cm = centimetres per file unit (FBX UnitScaleFactor).
inline std::string fbx_text(std::span<const FbxNode> nodes, int up_axis = 1, double unit_cm = 1) {
  const auto v3 = [](Vec3 v) {
    char b[96];
    std::snprintf(b, sizeof b, "%g,%g,%g", static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z));
    return std::string(b);
  };
  std::string s = "; FBX 7.4.0 project file\nFBXHeaderExtension:  {\n\tFBXHeaderVersion: 1003\n\tFBXVersion: 7400\n}\n";
  s += "GlobalSettings:  {\n\tVersion: 1000\n\tProperties70:  {\n";
  if (up_axis == 2)
    s += "\t\tP: \"UpAxis\", \"int\", \"Integer\", \"\",2\n\t\tP: \"UpAxisSign\", \"int\", \"Integer\", \"\",1\n"
         "\t\tP: \"FrontAxis\", \"int\", \"Integer\", \"\",1\n\t\tP: \"FrontAxisSign\", \"int\", \"Integer\", \"\",-1\n";
  else
    s += "\t\tP: \"UpAxis\", \"int\", \"Integer\", \"\",1\n\t\tP: \"UpAxisSign\", \"int\", \"Integer\", \"\",1\n"
         "\t\tP: \"FrontAxis\", \"int\", \"Integer\", \"\",2\n\t\tP: \"FrontAxisSign\", \"int\", \"Integer\", \"\",1\n";
  s += "\t\tP: \"CoordAxis\", \"int\", \"Integer\", \"\",0\n\t\tP: \"CoordAxisSign\", \"int\", \"Integer\", \"\",1\n";
  s += "\t\tP: \"UnitScaleFactor\", \"double\", \"Number\", \"\"," + std::to_string(unit_cm) + "\n\t}\n}\n";
  s += "Objects:  {\n";
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    const FbxNode& n = nodes[i];
    const std::string type = n.bone ? "LimbNode" : "Null";
    s += "\tNodeAttribute: " + std::to_string(1000 + i) + ", \"NodeAttribute::\", \"" + type + "\" {\n";
    s += n.bone ? "\t\tTypeFlags: \"Skeleton\"\n\t}\n" : "\t\tTypeFlags: \"Null\"\n\t}\n";
    s += "\tModel: " + std::to_string(2000 + i) + ", \"Model::" + n.name + "\", \"" + type + "\" {\n\t\tVersion: 232\n";
    s += "\t\tProperties70:  {\n\t\t\tP: \"Lcl Translation\", \"Lcl Translation\", \"\", \"A\"," + v3(n.t) + "\n";
    s += "\t\t\tP: \"Lcl Rotation\", \"Lcl Rotation\", \"\", \"A\"," + v3(n.r) + "\n";
    s += "\t\t\tP: \"Lcl Scaling\", \"Lcl Scaling\", \"\", \"A\"," + v3(n.scale) + "\n\t\t}\n\t}\n";
  }
  s += "}\nConnections:  {\n";
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    s += "\tC: \"OO\"," + std::to_string(2000 + i) + "," + (nodes[i].parent < 0 ? "0" : std::to_string(2000 + nodes[i].parent)) + "\n";
    s += "\tC: \"OO\"," + std::to_string(1000 + i) + "," + std::to_string(2000 + i) + "\n";
  }
  s += "}\n";
  return s;
}

inline std::vector<std::byte> fbx_bytes(std::span<const FbxNode> nodes, int up_axis = 1, double unit_cm = 1) {
  const std::string s = fbx_text(nodes, up_axis, unit_cm);
  const auto* p = reinterpret_cast<const std::byte*>(s.data());
  return {p, p + s.size()};
}

}  // namespace chaos::test
