#pragma once

// Finds the texture files an FBX names, under the FBX's own folder (phase 4b design): FBX files from other
// machines store paths that do not exist here, so only the file name is used.

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace chaos {

// The last path component, whichever separator ('\\' or '/') the FBX's machine used.
std::string texture_file_name(std::string_view fbx_path);

// The file named file_name (case-insensitive), searched in fbx_dir, then folders below it, shallowest first,
// at most 3 levels deep and 10,000 entries. nullopt when not found.
std::optional<std::filesystem::path> find_texture(const std::filesystem::path& fbx_dir, std::string_view file_name);

// Image files (.png .jpg .jpeg .tga .tif .tiff .psd .bmp) in the same search, sorted by path.
std::vector<std::filesystem::path> texture_candidates(const std::filesystem::path& fbx_dir);

}  // namespace chaos
