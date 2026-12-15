#include "rig/texture_find.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>

using namespace chaos;
namespace fs = std::filesystem;

namespace {

struct TempDir {
  fs::path root = fs::temp_directory_path() / "chaos_texture_find";
  TempDir() {
    fs::remove_all(root);
    fs::create_directories(root);
  }
  ~TempDir() { fs::remove_all(root); }
  void touch(const fs::path& rel) const {
    fs::create_directories((root / rel).parent_path());
    std::ofstream(root / rel) << "x";
  }
};

}  // namespace

TEST_CASE("texture_file_name takes the last component of any OS path", "[texture]") {
  CHECK(texture_file_name("D:\\a\\b\\X.png") == "X.png");
  CHECK(texture_file_name("../w/y z.png") == "y z.png");
  CHECK(texture_file_name("G:/My Drive/t\\base.jpg") == "base.jpg");
  CHECK(texture_file_name("plain.tga") == "plain.tga");
  CHECK(texture_file_name("") == "");
}

TEST_CASE("find_texture matches the file name case-insensitively under the rig folder", "[texture]") {
  const TempDir t;
  t.touch("Textures/x.PNG");
  const auto found = find_texture(t.root, "X.png");
  REQUIRE(found.has_value());
  CHECK(found->filename() == "x.PNG");
  CHECK_FALSE(find_texture(t.root, "missing.png").has_value());
  CHECK_FALSE(find_texture(t.root, "").has_value());
}

TEST_CASE("find_texture prefers the rig folder and stops below depth 3", "[texture]") {
  const TempDir t;
  t.touch("a.png");
  t.touch("sub/a.png");
  t.touch("1/2/3/deep.png");
  t.touch("1/2/3/4/deeper.png");
  CHECK(find_texture(t.root, "a.png") == t.root / "a.png");
  CHECK(find_texture(t.root, "deep.png").has_value());
  CHECK_FALSE(find_texture(t.root, "deeper.png").has_value());
}

TEST_CASE("texture_candidates lists image files only, sorted", "[texture]") {
  const TempDir t;
  t.touch("b.JPG");
  t.touch("Textures/a.png");
  t.touch("notes.txt");
  t.touch("rig.fbx");
  const auto c = texture_candidates(t.root);
  REQUIRE(c.size() == 2);
  CHECK(c[0] == t.root / "Textures/a.png");
  CHECK(c[1] == t.root / "b.JPG");
}
