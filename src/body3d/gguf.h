#pragma once

// Minimal GGUF v3 reader: the F32/F16 tensors of the SAM 3D Body head file (pipeline.gguf).

#include "core/error.h"

#include <cstdint>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace chaos {

struct GgufTensor {
  std::vector<int64_t> dims;  // as stored: dims[0] is the fastest-varying (input) axis
  std::vector<float> data;    // F16 widened to F32
};
using GgufTensors = std::map<std::string, GgufTensor>;

// io if unreadable; truncated if any offset runs past the file; unsupported_version for a non-v3 file or a
// tensor type other than F32/F16.
Result<GgufTensors> read_gguf(const std::filesystem::path& path);

}  // namespace chaos
