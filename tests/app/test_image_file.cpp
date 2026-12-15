#include "app/image_file.h"
#include "image_write.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>

using namespace chaos;
namespace fs = std::filesystem;

TEST_CASE("load_image decodes a PNG to RGBA8", "[image]") {
  const fs::path p = fs::temp_directory_path() / "chaos_image_2x1.png";
  REQUIRE(test::write_png(p, 2, 1, {255, 0, 0, 255, 0, 128, 255, 255}));
  const auto img = load_image(p);
  fs::remove(p);
  REQUIRE(img.has_value());
  CHECK(img->width == 2);
  CHECK(img->height == 1);
  CHECK(img->rgba == std::vector<std::uint8_t>{255, 0, 0, 255, 0, 128, 255, 255});
}

TEST_CASE("load_image keeps straight alpha", "[image]") {
  const fs::path p = fs::temp_directory_path() / "chaos_image_alpha.png";
  REQUIRE(test::write_png(p, 1, 1, {200, 100, 50, 128}));
  const auto img = load_image(p);
  fs::remove(p);
  REQUIRE(img.has_value());
  CHECK(img->rgba[3] == 128);
  CHECK(std::abs(int(img->rgba[0]) - 200) <= 2);
}

TEST_CASE("load_image refuses a file that is not an image, and a missing file", "[image]") {
  const fs::path p = fs::temp_directory_path() / "chaos_image_text.png";
  std::ofstream(p) << "not an image";
  const auto bad = load_image(p);
  fs::remove(p);
  REQUIRE_FALSE(bad.has_value());
  CHECK(bad.error().code == Errc::invalid_argument);
  const auto missing = load_image(fs::temp_directory_path() / "chaos_no_such_image.png");
  REQUIRE_FALSE(missing.has_value());
  CHECK(missing.error().code == Errc::io);
}
