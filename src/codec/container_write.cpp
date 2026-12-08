#include "codec/container.h"

#define XXH_INLINE_ALL
#include <xxhash.h>

namespace chaos {
namespace {

void put_u16(std::vector<std::byte>& out, std::uint16_t v) {
  for (int i = 0; i < 2; ++i) out.push_back(static_cast<std::byte>(v >> (8 * i)));
}
void put_u32(std::vector<std::byte>& out, std::uint32_t v) {
  for (int i = 0; i < 4; ++i) out.push_back(static_cast<std::byte>(v >> (8 * i)));
}
void put_u64(std::vector<std::byte>& out, std::uint64_t v) {
  for (int i = 0; i < 8; ++i) out.push_back(static_cast<std::byte>(v >> (8 * i)));
}
size_t padded(size_t n) { return (n + 15) & ~size_t{15}; }

void put_chunk(std::vector<std::byte>& out, const ChunkIn& c) {
  const size_t start = out.size();
  put_u32(out, static_cast<std::uint32_t>(c.payload.size()));
  for (char ch : c.type) out.push_back(static_cast<std::byte>(ch));
  put_u32(out, c.flags);
  put_u32(out, 0);  // reserved
  out.insert(out.end(), c.payload.begin(), c.payload.end());
  const std::uint64_t hash = XXH64(out.data() + start, 16 + c.payload.size(), 0);
  out.resize(start + 16 + padded(c.payload.size()), std::byte{0});
  put_u64(out, hash);
  put_u64(out, 0);  // reserved
}

}  // namespace

std::vector<std::byte> write_container(std::span<const ChunkIn> chunks) {
  size_t total = 16 + 32;  // header + END
  for (const auto& c : chunks) total += 32 + padded(c.payload.size());

  std::vector<std::byte> out;
  out.reserve(total);
  for (unsigned char b : kSignature) out.push_back(static_cast<std::byte>(b));
  put_u16(out, kContainerMajor);
  put_u16(out, kContainerMinor);
  put_u32(out, 0);  // file flags

  for (const auto& c : chunks) put_chunk(out, c);
  put_chunk(out, {kChunkEnd, kChunkCritical, {}});
  return out;
}

}  // namespace chaos
