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

// One triangle (0,0,0), (10,0,0), (0,10,0) in file units under the scene root, normals +Z, UVs (0,0) (1,0) (0,1),
// one material with a diffuse texture, skinned with weight 1 to node `bone` (−1: no skin).
struct FbxMesh {
  int bone = 0;
  std::string material = "Skin";
  std::string texture;  // texture file name as stored; "" = no texture
  Vec3 bind_offset{};   // the skin was bound with the bone this far (file units) from where the file saves it
  int parent = -1;      // node the mesh hangs under, −1 = scene root
  int blend_bone = -1;  // ≥ 0: every vertex is weighted 0.5 to `bone` and 0.5 to this node
};

// up_axis 1 = Y up, 2 = Z up; unit_cm = centimetres per file unit (FBX UnitScaleFactor).
inline std::string fbx_text(std::span<const FbxNode> nodes, int up_axis = 1, double unit_cm = 1,
                            std::span<const FbxMesh> meshes = {}) {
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
  for (std::size_t m = 0; m < meshes.size(); ++m) {
    const std::string id = std::to_string(3000 + 10 * m);
    const auto at = [&](int k) { return std::to_string(3000 + 10 * m + static_cast<std::size_t>(k)); };
    s += "\tGeometry: " + id + ", \"Geometry::Tri\", \"Mesh\" {\n\t\tVertices: *9 {\n\t\t\ta: 0,0,0,10,0,0,0,10,0\n\t\t}\n";
    s += "\t\tPolygonVertexIndex: *3 {\n\t\t\ta: 0,1,-3\n\t\t}\n\t\tGeometryVersion: 124\n";
    s += "\t\tLayerElementNormal: 0 {\n\t\t\tVersion: 101\n\t\t\tName: \"\"\n\t\t\tMappingInformationType: \"ByPolygonVertex\"\n"
         "\t\t\tReferenceInformationType: \"Direct\"\n\t\t\tNormals: *9 {\n\t\t\t\ta: 0,0,1,0,0,1,0,0,1\n\t\t\t}\n\t\t}\n";
    s += "\t\tLayerElementUV: 0 {\n\t\t\tVersion: 101\n\t\t\tName: \"map1\"\n\t\t\tMappingInformationType: \"ByPolygonVertex\"\n"
         "\t\t\tReferenceInformationType: \"Direct\"\n\t\t\tUV: *6 {\n\t\t\t\ta: 0,0,1,0,0,1\n\t\t\t}\n\t\t}\n";
    s += "\t\tLayerElementMaterial: 0 {\n\t\t\tVersion: 101\n\t\t\tName: \"\"\n\t\t\tMappingInformationType: \"AllSame\"\n"
         "\t\t\tReferenceInformationType: \"IndexToDirect\"\n\t\t\tMaterials: *1 {\n\t\t\t\ta: 0\n\t\t\t}\n\t\t}\n";
    s += "\t\tLayer: 0 {\n\t\t\tVersion: 100\n";
    for (const char* t : {"LayerElementNormal", "LayerElementUV", "LayerElementMaterial"})
      s += std::string("\t\t\tLayerElement:  {\n\t\t\t\tType: \"") + t + "\"\n\t\t\t\tTypedIndex: 0\n\t\t\t}\n";
    s += "\t\t}\n\t}\n";
    s += "\tModel: " + at(1) + ", \"Model::TriMesh\", \"Mesh\" {\n\t\tVersion: 232\n\t}\n";
    s += "\tMaterial: " + at(2) + ", \"Material::" + meshes[m].material + "\", \"\" {\n\t\tVersion: 102\n\t\tShadingModel: \"phong\"\n"
         "\t\tProperties70:  {\n\t\t\tP: \"DiffuseColor\", \"Color\", \"\", \"A\",0.8,0.6,0.4\n\t\t}\n\t}\n";
    if (!meshes[m].texture.empty())
      s += "\tTexture: " + at(3) + ", \"Texture::tex\", \"\" {\n\t\tType: \"TextureVideoClip\"\n\t\tVersion: 202\n\t\tFileName: \"" +
           meshes[m].texture + "\"\n\t\tRelativeFilename: \"" + meshes[m].texture + "\"\n\t}\n";
    const auto world = [&](int bone) {  // bone world position, file units (bones here carry translation only)
      Vec3 w{};
      for (int b = bone; b >= 0; b = nodes[static_cast<std::size_t>(b)].parent) w = w + nodes[static_cast<std::size_t>(b)].t;
      return w;
    };
    const std::string weight = meshes[m].blend_bone >= 0 ? "0.5" : "1";
    if (meshes[m].blend_bone >= 0) {
      const Vec3 w2 = world(meshes[m].blend_bone);
      s += "\tDeformer: " + at(6) + ", \"SubDeformer::Cluster2\", \"Cluster\" {\n\t\tVersion: 100\n"
           "\t\tIndexes: *3 {\n\t\t\ta: 0,1,2\n\t\t}\n\t\tWeights: *3 {\n\t\t\ta: 0.5,0.5,0.5\n\t\t}\n"
           "\t\tTransform: *16 {\n\t\t\ta: 1,0,0,0,0,1,0,0,0,0,1,0," + v3(Vec3{} - w2) + ",1\n\t\t}\n"
           "\t\tTransformLink: *16 {\n\t\t\ta: 1,0,0,0,0,1,0,0,0,0,1,0," + v3(w2) + ",1\n\t\t}\n\t}\n";
    }
    if (meshes[m].bone >= 0) {
      const Vec3 w = world(meshes[m].bone);
      s += "\tDeformer: " + at(4) + ", \"Deformer::Skin\", \"Skin\" {\n\t\tVersion: 101\n\t}\n";
      s += "\tDeformer: " + at(5) + ", \"SubDeformer::Cluster\", \"Cluster\" {\n\t\tVersion: 100\n"
           "\t\tIndexes: *3 {\n\t\t\ta: 0,1,2\n\t\t}\n\t\tWeights: *3 {\n\t\t\ta: " + weight + "," + weight + "," + weight + "\n\t\t}\n"
           "\t\tTransform: *16 {\n\t\t\ta: 1,0,0,0,0,1,0,0,0,0,1,0," + v3(Vec3{} - (w + meshes[m].bind_offset)) + ",1\n\t\t}\n"
           "\t\tTransformLink: *16 {\n\t\t\ta: 1,0,0,0,0,1,0,0,0,0,1,0," + v3(w + meshes[m].bind_offset) + ",1\n\t\t}\n\t}\n";
    }
  }
  s += "}\nConnections:  {\n";
  for (std::size_t m = 0; m < meshes.size(); ++m) {
    const auto at = [&](int k) { return std::to_string(3000 + 10 * m + static_cast<std::size_t>(k)); };
    s += "\tC: \"OO\"," + at(1) + "," + (meshes[m].parent < 0 ? "0" : std::to_string(2000 + meshes[m].parent)) + "\n\tC: \"OO\"," + at(0) + "," + at(1) + "\n\tC: \"OO\"," + at(2) + "," + at(1) + "\n";
    if (!meshes[m].texture.empty()) s += "\tC: \"OP\"," + at(3) + "," + at(2) + ", \"DiffuseColor\"\n";
    if (meshes[m].bone >= 0)
      s += "\tC: \"OO\"," + at(4) + "," + at(0) + "\n\tC: \"OO\"," + at(5) + "," + at(4) + "\n\tC: \"OO\"," +
           std::to_string(2000 + meshes[m].bone) + "," + at(5) + "\n";
    if (meshes[m].blend_bone >= 0)
      s += "\tC: \"OO\"," + at(6) + "," + at(4) + "\n\tC: \"OO\"," + std::to_string(2000 + meshes[m].blend_bone) + "," + at(6) + "\n";
  }
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    s += "\tC: \"OO\"," + std::to_string(2000 + i) + "," + (nodes[i].parent < 0 ? "0" : std::to_string(2000 + nodes[i].parent)) + "\n";
    s += "\tC: \"OO\"," + std::to_string(1000 + i) + "," + std::to_string(2000 + i) + "\n";
  }
  s += "}\n";
  return s;
}

inline std::vector<std::byte> fbx_bytes(std::span<const FbxNode> nodes, int up_axis = 1, double unit_cm = 1,
                                        std::span<const FbxMesh> meshes = {}) {
  const std::string s = fbx_text(nodes, up_axis, unit_cm, meshes);
  const auto* p = reinterpret_cast<const std::byte*>(s.data());
  return {p, p + s.size()};
}

}  // namespace chaos::test
