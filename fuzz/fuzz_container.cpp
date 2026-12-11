#include "codec/clip_codec.h"
#include "codec/container.h"

#include <array>
#include <cstdlib>

namespace {
constexpr std::array<chaos::FourCC, 8> kKnown{chaos::fourcc("SKEL"), chaos::fourcc("TRAK"), chaos::fourcc("SEGM"),
                                              chaos::fourcc("CNTC"), chaos::fourcc("EVNT"), chaos::fourcc("META"),
                                              chaos::fourcc("RIGS"), chaos::fourcc("CONF")};
}

extern "C" int LLVMFuzzerTestOneInput(const unsigned char* data, size_t size) {
  std::span<const std::byte> file(reinterpret_cast<const std::byte*>(data), size);
  (void)chaos::decode_clip(file);  // must never crash, whatever the bytes
  auto r = chaos::parse_container(file, kKnown);
  if (!r) return 0;
  for (const auto& c : r->chunks) {
    const std::byte* begin = c.payload.data();
    const std::byte* end = begin + c.payload.size();
    if (begin < file.data() || end > file.data() + file.size()) std::abort();
  }
  return 0;
}
