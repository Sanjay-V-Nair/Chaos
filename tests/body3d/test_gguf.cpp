#include "body3d/gguf.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

namespace {
const std::filesystem::path kGguf = std::filesystem::path(CHAOS_SAM3DB_DIR) / "pipeline.gguf";
}

TEST_CASE("pipeline.gguf holds the MHR and camera heads") {
  auto t = chaos::read_gguf(kGguf);
  REQUIRE(t.has_value());
  CHECK(t->at("mhr_proj.fc0.weight").dims == std::vector<int64_t>{1024, 1024});
  CHECK(t->at("mhr_proj.fc1.bias").dims == std::vector<int64_t>{519});
  CHECK(t->at("cam_proj.fc1.weight").dims == std::vector<int64_t>{1024, 3});
  CHECK(t->at("mhr_proj.fc1.weight").data.size() == 1024u * 519u);
  for (const auto& [name, tensor] : *t)
    for (float v : tensor.data) REQUIRE(std::isfinite(v));
}

TEST_CASE("a truncated gguf is rejected") {
  const auto cut = std::filesystem::temp_directory_path() / "chaos_cut.gguf";
  {
    std::ifstream in(kGguf, std::ios::binary);
    std::vector<char> head(100);
    in.read(head.data(), 100);
    std::ofstream(cut, std::ios::binary).write(head.data(), 100);
  }
  auto t = chaos::read_gguf(cut);
  REQUIRE_FALSE(t.has_value());
  CHECK(t.error().code == chaos::Errc::truncated);
}

TEST_CASE("a missing gguf is an io error") {
  auto t = chaos::read_gguf("/nonexistent/pipeline.gguf");
  REQUIRE_FALSE(t.has_value());
  CHECK(t.error().code == chaos::Errc::io);
}
