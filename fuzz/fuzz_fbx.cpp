// Fuzzes the FBX importer (spec §13). The fuzz build has no media libraries, so bone mapping is not fuzzed here.
#include "rig/fbx_import.h"

#include <cstddef>
#include <cstdint>
#include <span>

extern "C" int LLVMFuzzerTestOneInput(const unsigned char* data, size_t size) {
  (void)chaos::import_fbx(std::span(reinterpret_cast<const std::byte*>(data), size));  // must never crash
  return 0;
}
