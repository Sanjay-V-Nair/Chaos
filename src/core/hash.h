#pragma once

#include "core/error.h"

#include <filesystem>
#include <string>

namespace chaos {

// XXH64 (seed 0) of the file's bytes as 16 lowercase hex characters. Streams the file.
Result<std::string> hash_file(const std::filesystem::path& path);

}  // namespace chaos
