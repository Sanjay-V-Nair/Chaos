#pragma once

// The .chaos container: a 16-byte file header followed by chunks.
// Byte layout and reader rules: docs/format/chaos-container.md

#include "codec/fourcc.h"
#include "core/error.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace chaos {

inline constexpr std::uint32_t kChunkCritical = 1u << 0;
// Required last chunk (empty, critical). A file without it was cut short.
inline constexpr FourCC kChunkEnd = fourcc("END ");
inline constexpr std::uint16_t kContainerMajor = 1;
inline constexpr std::uint16_t kContainerMinor = 0;
inline constexpr std::array<unsigned char, 8> kSignature{0x89, 'C', 'H', 'A', 'O', 'S', 0x0D, 0x0A};

struct ChunkIn {
  FourCC type;
  std::uint32_t flags;
  std::span<const std::byte> payload;
};

// Appends the END chunk. Payloads larger than 4 GiB cannot be represented; callers never produce them.
std::vector<std::byte> write_container(std::span<const ChunkIn> chunks);

struct Chunk {
  FourCC type;
  std::uint32_t flags;
  std::span<const std::byte> payload;  // points into the parsed file
};

struct Container {
  std::uint16_t major;
  std::uint16_t minor;
  std::uint32_t flags;
  std::vector<Chunk> chunks;  // known types only, file order

  const Chunk* find(FourCC type) const;  // nullptr if absent
};

// Validates the whole file before returning. Spans point into `file`; keep it alive.
Result<Container> parse_container(std::span<const std::byte> file, std::span<const FourCC> known_types);

}  // namespace chaos
