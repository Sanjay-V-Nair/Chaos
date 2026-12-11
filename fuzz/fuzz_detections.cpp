#include "pose2d/detections_io.h"

#include <cstdlib>

// The detection cache is read back from the project folder, which the user may edit or corrupt.
extern "C" int LLVMFuzzerTestOneInput(const unsigned char* data, size_t size) {
  std::span<const std::byte> file(reinterpret_cast<const std::byte*>(data), size);
  auto r = chaos::decode_detections(file);  // must never crash, whatever the bytes
  if (!r) return 0;
  if (r->times.size() != r->frames.size()) std::abort();
  for (size_t i = 0; i < r->cuts.size(); ++i)
    if (r->cuts[i] <= 0 || static_cast<size_t>(r->cuts[i]) >= r->frames.size() || (i > 0 && r->cuts[i] <= r->cuts[i - 1]))
      std::abort();
  return 0;
}
