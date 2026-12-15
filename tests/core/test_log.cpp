#include "core/log.h"

#include <catch2/catch_test_macros.hpp>

#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <sys/wait.h>
#include <unistd.h>

namespace fs = std::filesystem;

namespace {

fs::path fresh(const char* name) {
  const fs::path d = fs::temp_directory_path() / name;
  fs::remove_all(d);
  return d;
}

std::string read_all(const fs::path& p) {
  std::ifstream in(p);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

}  // namespace

TEST_CASE("log file records every level, one line each, and keeps only recent runs", "[log]") {
  const fs::path dir = fresh("chaos_log_file");
  fs::create_directories(dir);
  for (int i = 0; i < 25; ++i) std::ofstream(dir / ("chaos-20000101-0000" + std::to_string(10 + i) + "-1.log")) << "old";
  std::ofstream(dir / "notes.txt") << "not ours";

  chaos::set_log_level(chaos::LogLevel::warn);
  const auto path = chaos::open_log_file(dir);
  REQUIRE(path.has_value());
  chaos::log(chaos::LogLevel::debug, "button load_rig");
  chaos::log(chaos::LogLevel::error, "it broke");
  CHECK(chaos::log_file_path() == *path);
  chaos::close_log_file();
  chaos::set_log_level(chaos::LogLevel::info);

  const std::string text = read_all(*path);
  CHECK(text.find("debug button load_rig\n") != std::string::npos);  // the file gets levels stderr hides
  CHECK(text.find("error it broke\n") != std::string::npos);
  std::size_t logs = 0;
  for (const auto& e : fs::directory_iterator(dir)) logs += e.path().extension() == ".log";
  CHECK(logs == chaos::kKeepLogs);
  CHECK(fs::exists(dir / "notes.txt"));
}

TEST_CASE("a crash writes the signal and a backtrace to the log file", "[log]") {
  const fs::path dir = fresh("chaos_log_crash");
  const pid_t child = fork();
  REQUIRE(child >= 0);
  if (child == 0) {
    std::signal(SIGABRT, SIG_DFL);  // not Catch2's handler: the child's death is the expected result
    if (!chaos::open_log_file(dir)) _exit(2);
    chaos::install_crash_log();
    chaos::log(chaos::LogLevel::info, "about to crash");
    std::abort();
  }
  int status = 0;
  waitpid(child, &status, 0);
  CHECK(WIFSIGNALED(status));
  REQUIRE(fs::exists(dir));
  std::string text;
  for (const auto& e : fs::directory_iterator(dir))
    if (e.path().extension() == ".log") text = read_all(e.path());
  CHECK(text.find("about to crash") != std::string::npos);
  CHECK(text.find("CRASH signal 6") != std::string::npos);
  CHECK(text.find("backtrace") != std::string::npos);
}
