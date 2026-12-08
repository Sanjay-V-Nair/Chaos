#include "codec/container.h"

#include <algorithm>
#include <cstring>
#include <string>

#define XXH_INLINE_ALL
#include <xxhash.h>

namespace chaos {
namespace {

template <class T>
T read_le(std::span<const std::byte> file, size_t offset) {
  T v = 0;
  for (size_t i = 0; i < sizeof(T); ++i) v |= static_cast<T>(std::to_integer<std::uint8_t>(file[offset + i])) << (8 * i);
  return v;
}

std::string type_name(FourCC type) { return std::string(type.begin(), type.end()); }

std::unexpected<Error> fail(Errc code, std::string message) {
  return std::unexpected(make_error(code, std::move(message)));
}

}  // namespace

const Chunk* Container::find(FourCC type) const {
  auto it = std::find_if(chunks.begin(), chunks.end(), [&](const Chunk& c) { return c.type == type; });
  return it == chunks.end() ? nullptr : &*it;
}

Result<Container> parse_container(std::span<const std::byte> file, std::span<const FourCC> known_types) {
  if (file.size() < 16) return fail(Errc::truncated, "file shorter than the 16-byte header");
  if (std::memcmp(file.data(), kSignature.data(), kSignature.size()) != 0)
    return fail(Errc::bad_signature, "not a .chaos file");

  Container out{read_le<std::uint16_t>(file, 8), read_le<std::uint16_t>(file, 10), read_le<std::uint32_t>(file, 12), {}};
  if (out.major != kContainerMajor)
    return fail(Errc::unsupported_version, "container major version " + std::to_string(out.major));

  std::vector<FourCC> seen;
  size_t pos = 16;
  while (pos < file.size()) {
    const std::uint64_t remaining = file.size() - pos;
    if (remaining < 16) return fail(Errc::truncated, "chunk header cut at offset " + std::to_string(pos));

    const std::uint64_t len = read_le<std::uint32_t>(file, pos);
    FourCC type;
    std::memcpy(type.data(), file.data() + pos + 4, 4);
    const std::uint32_t flags = read_le<std::uint32_t>(file, pos + 8);

    const std::uint64_t padded = (len + 15) & ~std::uint64_t{15};
    const std::uint64_t chunk_size = 16 + padded + 16;
    if (len > file.size())
      return fail(Errc::out_of_range, "chunk " + type_name(type) + " declares " + std::to_string(len) + " bytes");
    if (chunk_size > remaining) return fail(Errc::truncated, "chunk " + type_name(type) + " cut at end of file");

    const size_t trailer = pos + 16 + static_cast<size_t>(padded);
    if (XXH64(file.data() + pos, 16 + static_cast<size_t>(len), 0) != read_le<std::uint64_t>(file, trailer))
      return fail(Errc::hash_mismatch, "chunk " + type_name(type) + " is corrupt");

    if (type == kChunkEnd) {
      if (pos + chunk_size != file.size()) return fail(Errc::out_of_range, "data after END chunk");
      return out;
    }

    if (std::find(seen.begin(), seen.end(), type) != seen.end())
      return fail(Errc::duplicate_chunk, "chunk " + type_name(type) + " appears twice");
    seen.push_back(type);

    const bool known = std::find(known_types.begin(), known_types.end(), type) != known_types.end();
    if (!known && (flags & kChunkCritical))
      return fail(Errc::unknown_critical_chunk, "unknown critical chunk " + type_name(type));
    if (known) out.chunks.push_back({type, flags, file.subspan(pos + 16, static_cast<size_t>(len))});

    pos += static_cast<size_t>(chunk_size);
  }
  return fail(Errc::truncated, "file ends without END chunk");
}

}  // namespace chaos
