#pragma once

#include <string_view>

namespace chaos {

enum class LogLevel { debug, info, warn, error };

// Writes "[level] message\n" to stderr when level >= the minimum.
void log(LogLevel level, std::string_view message);
void set_log_level(LogLevel min);

}  // namespace chaos
