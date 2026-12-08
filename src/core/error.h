#pragma once

#include <expected>
#include <string>
#include <string_view>

namespace chaos {

enum class Errc {
  io,
  bad_signature,
  unsupported_version,
  truncated,
  bad_alignment,
  hash_mismatch,
  unknown_critical_chunk,
  duplicate_chunk,
  out_of_range,
  invalid_argument,
  command_failed,
  nothing_to_undo,
  nothing_to_redo,
  unknown_command,
  vulkan,
};

struct Error {
  Errc code;
  std::string message;
};

template <class T>
using Result = std::expected<T, Error>;

Error make_error(Errc code, std::string message);
std::string_view to_string(Errc code);

}  // namespace chaos
