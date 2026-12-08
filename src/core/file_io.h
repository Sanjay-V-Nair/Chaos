#pragma once

#include "core/error.h"

#include <cstddef>
#include <filesystem>
#include <span>
#include <vector>

namespace chaos {

Result<std::vector<std::byte>> read_file(const std::filesystem::path& path);

// Writes <path>.tmp-<pid> beside the target, fsyncs it, then renames it over
// the target. On failure the old file is untouched and the temp is removed.
Result<void> write_file_atomic(const std::filesystem::path& path, std::span<const std::byte> data);

}  // namespace chaos
