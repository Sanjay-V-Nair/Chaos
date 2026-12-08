#include "media/video_decoder.h"
#include "synth_video.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <unistd.h>

namespace fs = std::filesystem;
using chaos::VideoDecoder;

namespace {
struct TempDir {
  fs::path path;
  TempDir() {
    static int n = 0;
    path = fs::temp_directory_path() / ("chaos_video_" + std::to_string(::getpid()) + "_" + std::to_string(n++));
    fs::create_directories(path);
  }
  ~TempDir() { fs::remove_all(path); }
};

std::vector<chaos::VideoFrame> decode_all(VideoDecoder& dec) {
  std::vector<chaos::VideoFrame> out;
  for (;;) {
    auto f = dec.next();
    REQUIRE(f.has_value());
    if (!*f) return out;
    out.push_back(std::move(**f));
  }
}

int red_at(const chaos::VideoFrame& f, int x, int y) { return f.rgb[(static_cast<size_t>(y) * f.width + x) * 3]; }
int centre_red(const chaos::VideoFrame& f) { return red_at(f, f.width / 2, f.height / 2); }

// Grey luma (limited range, BT.601) to the RGB value the decoder should produce.
int luma_to_rgb(int y) { return static_cast<int>(std::lround((y - 16) * 255.0 / 219.0)); }
}  // namespace

TEST_CASE("decodes every frame with exact variable timestamps") {
  TempDir tmp;
  std::vector<double> t{0.0, 0.04, 0.1, 0.5, 0.52};
  chaos::test::write_test_video(tmp.path / "vfr.mp4", 64, 48, t);
  auto dec = VideoDecoder::open(tmp.path / "vfr.mp4", {.hardware = false});
  REQUIRE(dec.has_value());
  REQUIRE((*dec)->info().width == 64);
  REQUIRE((*dec)->info().height == 48);
  auto frames = decode_all(**dec);
  REQUIRE(frames.size() == 5);
  for (size_t i = 0; i < frames.size(); ++i) {
    REQUIRE(std::abs(frames[i].time_s - t[i]) < 0.001);
    REQUIRE(frames[i].width == 64);
    REQUIRE(frames[i].height == 48);
    REQUIRE(frames[i].rgb.size() == 64u * 48u * 3u);
    REQUIRE(std::abs(centre_red(frames[i]) - luma_to_rgb(20 + 20 * static_cast<int>(i))) <= 6);
  }
}

TEST_CASE("rotation metadata gives upright frames") {
  TempDir tmp;
  std::vector<double> t{0.0, 0.04};
  chaos::test::write_test_video(tmp.path / "rot.mp4", 64, 48, t, 90);
  auto dec = VideoDecoder::open(tmp.path / "rot.mp4", {.hardware = false});
  REQUIRE(dec.has_value());
  REQUIRE((*dec)->info().rotation_deg == 90);
  REQUIRE((*dec)->info().width == 48);
  REQUIRE((*dec)->info().height == 64);
  for (const auto& f : decode_all(**dec)) {
    REQUIRE(f.width == 48);
    REQUIRE(f.height == 64);
    // The white top band of the stored frame ends up on the right after a clockwise turn.
    REQUIRE(red_at(f, 46, 32) > 200);
    REQUIRE(red_at(f, 1, 32) < 60);
  }
}

TEST_CASE("corrupt packets become gaps, not failures") {
  TempDir tmp;
  std::vector<double> t;
  for (int i = 0; i < 30; ++i) t.push_back(i / 30.0);
  const fs::path file = tmp.path / "bad.mp4";
  chaos::test::write_test_video(file, 64, 48, t);
  {
    // Damage the middle of the frame data (the mdat box), not the index.
    std::string bytes(fs::file_size(file), '\0');
    std::ifstream(file, std::ios::binary).read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    const size_t mdat = bytes.find("mdat");
    REQUIRE(mdat != std::string::npos);
    size_t box_size = 0;  // big-endian u32 just before the type
    for (size_t i = 4; i > 0; --i) box_size = (box_size << 8) | static_cast<unsigned char>(bytes[mdat - i]);
    std::fstream f(file, std::ios::in | std::ios::out | std::ios::binary);
    f.seekp(static_cast<std::streamoff>(mdat + 4 + box_size / 2));
    std::string junk(64, '\xFF');
    f.write(junk.data(), static_cast<std::streamsize>(junk.size()));
  }
  auto dec = VideoDecoder::open(file, {.hardware = false});
  REQUIRE(dec.has_value());
  auto frames = decode_all(**dec);  // decode_all fails the test if next() ever errors
  REQUIRE(frames.size() > 0);
  REQUIRE(frames.size() < 30);
  REQUIRE((*dec)->gap_count() > 0);
}

TEST_CASE("hardware path decodes the same frame count") {
  TempDir tmp;
  std::vector<double> t{0.0, 0.04, 0.1, 0.5, 0.52};
  chaos::test::write_test_video(tmp.path / "hw.mp4", 64, 48, t);
  auto dec = VideoDecoder::open(tmp.path / "hw.mp4", {.hardware = true});
  REQUIRE(dec.has_value());
  REQUIRE(decode_all(**dec).size() == 5);
}

TEST_CASE("missing file is io error naming the path") {
  auto dec = VideoDecoder::open("/no/such/clip.mp4");
  REQUIRE_FALSE(dec.has_value());
  REQUIRE(dec.error().code == chaos::Errc::io);
  REQUIRE(dec.error().message.find("/no/such/clip.mp4") != std::string::npos);
}
