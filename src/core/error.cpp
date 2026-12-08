#include "core/error.h"

namespace chaos {

Error make_error(Errc code, std::string message) { return Error{code, std::move(message)}; }

std::string_view to_string(Errc code) {
  switch (code) {
    case Errc::io: return "io";
    case Errc::bad_signature: return "bad_signature";
    case Errc::unsupported_version: return "unsupported_version";
    case Errc::truncated: return "truncated";
    case Errc::bad_alignment: return "bad_alignment";
    case Errc::hash_mismatch: return "hash_mismatch";
    case Errc::unknown_critical_chunk: return "unknown_critical_chunk";
    case Errc::duplicate_chunk: return "duplicate_chunk";
    case Errc::out_of_range: return "out_of_range";
    case Errc::invalid_argument: return "invalid_argument";
    case Errc::command_failed: return "command_failed";
    case Errc::nothing_to_undo: return "nothing_to_undo";
    case Errc::nothing_to_redo: return "nothing_to_redo";
    case Errc::unknown_command: return "unknown_command";
    case Errc::vulkan: return "vulkan";
    case Errc::missing_chunk: return "missing_chunk";
    case Errc::cancelled: return "cancelled";
    case Errc::no_subject: return "no_subject";
  }
  return "unknown";
}

}  // namespace chaos
