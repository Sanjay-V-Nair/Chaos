#pragma once

// FBX → Rig with ufbx (spec §9.1). Bones are nodes with a bone attribute (LimbNode, Root, Limb); a bone's parent is
// its nearest bone ancestor. The bind pose is each bone's world transform at rest, converted to metres, Y up,
// right-handed. Files with no bones, more than 1024 bones or non-uniform scale are rejected.

#include "core/error.h"
#include "rig/rig.h"

#include <cstddef>
#include <filesystem>
#include <span>

namespace chaos {

Result<Rig> import_fbx(std::span<const std::byte> bytes);
Result<Rig> load_fbx(const std::filesystem::path& path);

}  // namespace chaos
