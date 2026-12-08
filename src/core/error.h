#pragma once

#include <exception>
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
  missing_chunk,
  cancelled,
  no_subject,
};

struct Error {
  Errc code;
  std::string message;
};

template <class T>
using Result = std::expected<T, Error>;

Error make_error(Errc code, std::string message);

// Runs fn and turns any escaping std::exception (bad_alloc, library errors) into Errc::io,
// for code paths where a throw would otherwise reach std::terminate.
template <class F>
auto guarded(F&& fn) -> decltype(fn()) {
  try {
    return fn();
  } catch (const std::exception& e) {
    return std::unexpected(make_error(Errc::io, std::string("unexpected exception: ") + e.what()));
  }
}
std::string_view to_string(Errc code);

}  // namespace chaos
