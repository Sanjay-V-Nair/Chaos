#include "core/log.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <exception>
#include <execinfo.h>
#include <mutex>
#include <pthread.h>
#include <string>
#include <unistd.h>
#include <vector>

#if defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(undefined_behavior_sanitizer)
#define CHAOS_SANITIZED 1
#endif
#endif
#if !defined(CHAOS_SANITIZED) && (defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_UNDEFINED__))
#define CHAOS_SANITIZED 1
#endif
#ifdef CHAOS_SANITIZED
#include <sanitizer/common_interface_defs.h>
#endif

namespace chaos {
namespace {

namespace fs = std::filesystem;

std::atomic<LogLevel> g_min{LogLevel::info};
std::mutex g_file_mutex;
std::FILE* g_file = nullptr;
fs::path g_path;
std::atomic<int> g_fd{-1};  // for the crash handler, which may not lock or allocate

const char* label(LogLevel level) {
  switch (level) {
    case LogLevel::debug: return "debug";
    case LogLevel::info: return "info";
    case LogLevel::warn: return "warn";
    case LogLevel::error: return "error";
  }
  return "?";
}

std::string stamp(const char* format) {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof buf, format, &tm);
  return buf;
}

std::string line_prefix() {
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::system_clock::now().time_since_epoch()).count() % 1000;
  std::uint64_t tid = 0;
  pthread_threadid_np(nullptr, &tid);
  char buf[64];
  std::snprintf(buf, sizeof buf, "%s.%03lld t%llu ", stamp("%F %T").c_str(), static_cast<long long>(ms),
                static_cast<unsigned long long>(tid));
  return buf;
}

// Our own run files only, oldest first by name (the name starts with the start time).
void prune(const fs::path& dir) {
  std::vector<fs::path> runs;
  std::error_code ec;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string name = it->path().filename().string();
    if (name.starts_with("chaos-") && it->path().extension() == ".log") runs.push_back(it->path());
  }
  std::ranges::sort(runs);
  for (std::size_t i = 0; i + kKeepLogs < runs.size(); ++i) {
    fs::remove(runs[i], ec);
    // Sanitizer reports belong to their run.
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
      if (it->path().filename().string().starts_with(runs[i].filename().string() + ".sanitizer")) fs::remove(it->path(), ec);
  }
}

void write_raw(int fd, const char* s) {
  std::size_t n = 0;
  while (s[n]) ++n;
  while (n > 0) {
    const ssize_t w = ::write(fd, s, n);
    if (w <= 0) return;
    s += w;
    n -= static_cast<std::size_t>(w);
  }
}

void write_backtrace(int fd) {
  write_raw(fd, "backtrace:\n");
  void* frames[64];
  const int n = backtrace(frames, 64);
  backtrace_symbols_fd(frames, n, fd);
}

constexpr std::array kCrashSignals{SIGABRT, SIGSEGV, SIGBUS, SIGILL, SIGFPE, SIGTRAP};
std::array<struct sigaction, kCrashSignals.size()> g_previous{};

void on_crash(int sig) {
  const int fd = g_fd.load();
  if (fd >= 0) {
    char buf[64];
    // snprintf is not async-signal-safe in theory; the process is dying and this is the most useful line.
    std::snprintf(buf, sizeof buf, "CRASH signal %d (%s)\n", sig, strsignal(sig));
    write_raw(fd, buf);
    write_backtrace(fd);
  }
  for (std::size_t i = 0; i < kCrashSignals.size(); ++i)
    if (kCrashSignals[i] == sig) sigaction(sig, &g_previous[i], nullptr);  // let the sanitizer or default finish
  raise(sig);
}

}  // namespace

void set_log_level(LogLevel min) { g_min.store(min); }

void log(LogLevel level, std::string_view message) {
  if (level >= g_min.load())
    std::fprintf(stderr, "[%s] %.*s\n", label(level), static_cast<int>(message.size()), message.data());
  std::lock_guard lock(g_file_mutex);
  if (!g_file) return;
  std::fprintf(g_file, "%s%s %.*s\n", line_prefix().c_str(), label(level), static_cast<int>(message.size()), message.data());
  std::fflush(g_file);
}

Result<fs::path> open_log_file(const fs::path& dir) {
  std::error_code ec;
  fs::create_directories(dir, ec);
  if (ec) return std::unexpected(make_error(Errc::io, "log folder " + dir.string() + ": " + ec.message()));
  const fs::path path = dir / ("chaos-" + stamp("%Y%m%d-%H%M%S") + "-" + std::to_string(getpid()) + ".log");
  std::FILE* f = std::fopen(path.c_str(), "a");
  if (!f) return std::unexpected(make_error(Errc::io, "cannot open log file " + path.string()));
  {
    std::lock_guard lock(g_file_mutex);
    if (g_file) std::fclose(g_file);
    g_file = f;
    g_path = path;
    g_fd.store(fileno(f));
  }
  prune(dir);
  return path;
}

fs::path log_file_path() {
  std::lock_guard lock(g_file_mutex);
  return g_path;
}

void close_log_file() {
  std::lock_guard lock(g_file_mutex);
  g_fd.store(-1);
  if (g_file) std::fclose(g_file);
  g_file = nullptr;
  g_path.clear();
}

void install_crash_log() {
  for (std::size_t i = 0; i < kCrashSignals.size(); ++i) {
    struct sigaction sa{};
    sa.sa_handler = on_crash;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_ONSTACK;
    sigaction(kCrashSignals[i], &sa, &g_previous[i]);
  }
  std::set_terminate([] {
    std::string what = "unknown";
    if (const auto e = std::current_exception()) {
      try {
        std::rethrow_exception(e);
      } catch (const std::exception& x) {
        what = x.what();
      } catch (...) {
      }
    }
    log(LogLevel::error, "std::terminate: uncaught exception: " + what);
    std::abort();  // the SIGABRT handler adds the backtrace
  });
#ifdef CHAOS_SANITIZED
  static std::string report = log_file_path().string() + ".sanitizer";
  if (!log_file_path().empty()) {
    __sanitizer_set_report_path(report.c_str());
    log(LogLevel::info, "sanitizer reports go to " + report + ".<pid>");
  }
#endif
}

}  // namespace chaos
