#pragma once

#include <optional>
#include <string>

namespace chaos {

enum class PathKind { folder, video, rig, image, clip };

// The native open dialog, limited to files of that kind; folders can be created in it. Blocks until it closes.
// It starts at `start` when that exists, else where macOS last left it. nullopt when the user cancels. Main thread only.
std::optional<std::string> pick_path(PathKind kind, const std::string& start);

}  // namespace chaos
