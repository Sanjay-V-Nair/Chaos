#include "core/file_io.h"
#include "core/hash.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <string>

#include <unistd.h>

namespace fs = std::filesystem;

TEST_CASE("hash_file is stable and 16 hex chars") {
  fs::path dir = fs::temp_directory_path() / ("chaos_hash_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  std::vector<std::byte> data(3 << 20, std::byte{7});  // spans several 1 MiB blocks
  REQUIRE(chaos::write_file_atomic(dir / "a.bin", data).has_value());
  auto h1 = chaos::hash_file(dir / "a.bin");
  auto h2 = chaos::hash_file(dir / "a.bin");
  REQUIRE(h1.has_value());
  REQUIRE(h1->size() == 16);
  REQUIRE(h1->find_first_not_of("0123456789abcdef") == std::string::npos);
  REQUIRE(*h1 == *h2);
  data.back() = std::byte{8};
  REQUIRE(chaos::write_file_atomic(dir / "a.bin", data).has_value());
  REQUIRE(chaos::hash_file(dir / "a.bin").value() != *h1);
  REQUIRE(chaos::hash_file(dir / "missing").error().code == chaos::Errc::io);
  fs::remove_all(dir);
}
