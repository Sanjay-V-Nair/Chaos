#include "core/file_io.h"
#include "project/project.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

namespace fs = std::filesystem;

namespace {
struct TempDir {
  fs::path path;
  TempDir() {
    static int n = 0;
    path = fs::temp_directory_path() / ("chaos_proj_" + std::to_string(::getpid()) + "_" + std::to_string(n++));
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ~TempDir() { fs::remove_all(path); }
};

void write_text(const fs::path& p, const std::string& s) { std::ofstream(p, std::ios::binary) << s; }

chaos::DetectionCache cache_for(const std::string& hash) {
  chaos::DetectionCache c;
  c.source_hash = hash;
  c.times = {0.0, 0.5};
  c.frames = {{}, {}};
  return c;
}
}  // namespace

TEST_CASE("create, save, open restores session and cache") {
  TempDir tmp;
  write_text(tmp.path / "clip.mp4", "fake video bytes");
  {
    auto p = chaos::Project::create(tmp.path / "proj", tmp.path / "clip.mp4");
    REQUIRE(p.has_value());
    auto& proj = **p;
    REQUIRE(proj.source_hash().size() == 16);
    REQUIRE(proj.commands().execute(chaos::make_set_subject_height(proj.session(), 1.9f)).has_value());
    REQUIRE(proj.commands().execute(chaos::make_select_subject(proj.session(), {0, 0})).has_value());
    REQUIRE(proj.store_detections(cache_for(proj.source_hash())).has_value());
    REQUIRE(proj.save().has_value());
    REQUIRE(proj.export_path("a") == tmp.path / "proj" / "exports" / "a.chaos");
  }
  auto p = chaos::Project::open(tmp.path / "proj");
  REQUIRE(p.has_value());
  auto& proj = **p;
  REQUIRE(proj.session().subject_height_m == 1.9f);
  REQUIRE(proj.session().subject->frame == 0);
  REQUIRE_FALSE(proj.detections_stale());
  REQUIRE_FALSE(proj.source_missing());
  REQUIRE(proj.detections().has_value());
  REQUIRE(proj.detections()->times == cache_for("").times);
  REQUIRE(fs::is_directory(tmp.path / "proj" / "exports"));
}

TEST_CASE("create refuses a non-empty directory") {
  TempDir tmp;
  write_text(tmp.path / "clip.mp4", "x");
  fs::create_directories(tmp.path / "proj");
  write_text(tmp.path / "proj" / "other.txt", "y");
  REQUIRE(chaos::Project::create(tmp.path / "proj", tmp.path / "clip.mp4").error().code == chaos::Errc::invalid_argument);
}

TEST_CASE("create with a missing source is io") {
  TempDir tmp;
  REQUIRE(chaos::Project::create(tmp.path / "proj", tmp.path / "none.mp4").error().code == chaos::Errc::io);
}

TEST_CASE("changed source marks detections stale") {
  TempDir tmp;
  write_text(tmp.path / "clip.mp4", "version one");
  {
    auto proj = chaos::Project::create(tmp.path / "proj", tmp.path / "clip.mp4").value();
    REQUIRE(proj->store_detections(cache_for(proj->source_hash())).has_value());
    REQUIRE(proj->save().has_value());
  }
  write_text(tmp.path / "clip.mp4", "version two");
  auto proj = chaos::Project::open(tmp.path / "proj").value();
  REQUIRE(proj->detections_stale());
  REQUIRE_FALSE(proj->detections().has_value());
}

TEST_CASE("moved source opens with source_missing") {
  TempDir tmp;
  write_text(tmp.path / "clip.mp4", "bytes");
  {
    auto proj = chaos::Project::create(tmp.path / "proj", tmp.path / "clip.mp4").value();
    REQUIRE(proj->store_detections(cache_for(proj->source_hash())).has_value());
    REQUIRE(proj->save().has_value());
  }
  fs::remove(tmp.path / "clip.mp4");
  auto proj = chaos::Project::open(tmp.path / "proj");
  REQUIRE(proj.has_value());
  REQUIRE((*proj)->source_missing());
  REQUIRE((*proj)->detections().has_value());  // cache still matches the hash on record
}

TEST_CASE("corrupt commands.log fails open with the line's error") {
  TempDir tmp;
  write_text(tmp.path / "clip.mp4", "bytes");
  REQUIRE(chaos::Project::create(tmp.path / "proj", tmp.path / "clip.mp4").value()->save().has_value());
  write_text(tmp.path / "proj" / "commands.log", "exec\tbogus\t1\n");
  auto proj = chaos::Project::open(tmp.path / "proj");
  REQUIRE_FALSE(proj.has_value());
  REQUIRE(proj.error().code == chaos::Errc::unknown_command);
}

TEST_CASE("open of a folder without a manifest is io") {
  TempDir tmp;
  REQUIRE(chaos::Project::open(tmp.path).error().code == chaos::Errc::io);
}
