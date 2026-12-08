#include "core/file_io.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <string>
#include <vector>

#include <unistd.h>

namespace fs = std::filesystem;

namespace {
struct TempDir {
  fs::path path;
  TempDir() {
    static int counter = 0;
    path = fs::temp_directory_path() / ("chaos_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++));
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ~TempDir() {
    std::error_code ec;
    fs::permissions(path, fs::perms::owner_all, ec);
    fs::remove_all(path, ec);
  }
};

std::vector<std::byte> bytes(std::string_view s) {
  std::vector<std::byte> out(s.size());
  for (size_t i = 0; i < s.size(); ++i) out[i] = static_cast<std::byte>(s[i]);
  return out;
}
}  // namespace

TEST_CASE("write then read round-trips bytes") {
  TempDir tmp;
  std::vector<std::byte> data{std::byte{1}, std::byte{2}, std::byte{3}};
  REQUIRE(chaos::write_file_atomic(tmp.path / "a.bin", data).has_value());
  auto r = chaos::read_file(tmp.path / "a.bin");
  REQUIRE(r.has_value());
  REQUIRE(*r == data);
}

TEST_CASE("write replaces an existing file") {
  TempDir tmp;
  REQUIRE(chaos::write_file_atomic(tmp.path / "a.bin", bytes("first version")).has_value());
  REQUIRE(chaos::write_file_atomic(tmp.path / "a.bin", bytes("B")).has_value());
  REQUIRE(chaos::read_file(tmp.path / "a.bin").value() == bytes("B"));
}

TEST_CASE("write into missing directory fails cleanly") {
  TempDir tmp;
  auto r = chaos::write_file_atomic(tmp.path / "no_such_dir" / "x.chaos", bytes("x"));
  REQUIRE_FALSE(r.has_value());
  REQUIRE(r.error().code == chaos::Errc::io);
  REQUIRE_FALSE(fs::exists(tmp.path / "no_such_dir"));
}

TEST_CASE("failed write leaves old file and no temp") {
  TempDir tmp;
  auto target = tmp.path / "keep.chaos";
  REQUIRE(chaos::write_file_atomic(target, bytes("old")).has_value());
  fs::permissions(tmp.path, fs::perms::owner_read | fs::perms::owner_exec);
  auto r = chaos::write_file_atomic(target, bytes("new"));
  fs::permissions(tmp.path, fs::perms::owner_all);
  REQUIRE_FALSE(r.has_value());
  REQUIRE(r.error().code == chaos::Errc::io);
  REQUIRE(chaos::read_file(target).value() == bytes("old"));
  for (const auto& entry : fs::directory_iterator(tmp.path))
    REQUIRE(entry.path().filename().string().find(".tmp-") == std::string::npos);
}

TEST_CASE("read of missing file is Errc::io") {
  TempDir tmp;
  auto r = chaos::read_file(tmp.path / "missing.chaos");
  REQUIRE_FALSE(r.has_value());
  REQUIRE(r.error().code == chaos::Errc::io);
}
