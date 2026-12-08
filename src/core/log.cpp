#include "core/log.h"

#include <atomic>
#include <cstdio>

namespace chaos {
namespace {
std::atomic<LogLevel> g_min{LogLevel::info};

const char* label(LogLevel level) {
  switch (level) {
    case LogLevel::debug: return "debug";
    case LogLevel::info: return "info";
    case LogLevel::warn: return "warn";
    case LogLevel::error: return "error";
  }
  return "?";
}
}  // namespace

void set_log_level(LogLevel min) { g_min.store(min); }

void log(LogLevel level, std::string_view message) {
  if (level < g_min.load()) return;
  std::fprintf(stderr, "[%s] %.*s\n", label(level), static_cast<int>(message.size()), message.data());
}

}  // namespace chaos
