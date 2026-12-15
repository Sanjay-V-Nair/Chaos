#pragma once

#include "core/error.h"

#include <cstddef>
#include <filesystem>
#include <string_view>

namespace chaos {

enum class LogLevel { debug, info, warn, error };

// Writes "[level] message\n" to stderr when level >= the minimum, and every level to the log file when one is open.
void log(LogLevel level, std::string_view message);
void set_log_level(LogLevel min);

// The event log: one file per run, "chaos-YYYYMMDD-HHMMSS-<pid>.log" in dir, each line
// "<local time> <thread> <level> <message>", flushed per line so a crash loses nothing. Older runs beyond
// kKeepLogs are deleted. Thread-safe.
inline constexpr std::size_t kKeepLogs = 20;
Result<std::filesystem::path> open_log_file(const std::filesystem::path& dir);
std::filesystem::path log_file_path();  // empty when none is open
void close_log_file();

// On a fatal signal (abort, segfault, bus error, illegal instruction, FP trap) or std::terminate: writes the cause
// and a backtrace to the log file, then lets the previous handler finish. Sanitizer reports go to
// "<log file>.sanitizer.<pid>" next to it.
void install_crash_log();

}  // namespace chaos
