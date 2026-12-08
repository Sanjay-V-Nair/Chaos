#include "pose2d/preprocess.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <vector>

using Catch::Approx;

TEST_CASE("letterbox scales by the long side and pads with 114 in BGR") {
  std::vector<std::uint8_t> rgb(4 * 2 * 3);
  for (size_t i = 0; i < rgb.size(); i += 3) {
    rgb[i] = 10;
    rgb[i + 1] = 20;
    rgb[i + 2] = 30;
  }
  auto lb = chaos::letterbox_bgr({rgb.data(), 4, 2});
  REQUIRE(lb.ratio == Approx(160.0f));
  REQUIRE(lb.chw.size() == 3u * 640u * 640u);
  REQUIRE(lb.chw[0] == Approx(30.0f));              // B plane
  REQUIRE(lb.chw[640 * 640] == Approx(20.0f));      // G plane
  REQUIRE(lb.chw[2 * 640 * 640] == Approx(10.0f));  // R plane
  const size_t below = 400 * 640 + 10;              // image is 320 rows tall
  REQUIRE(lb.chw[below] == Approx(114.0f));
  REQUIRE(lb.chw[640 * 640 + below] == Approx(114.0f));
  REQUIRE(lb.chw[2 * 640 * 640 + below] == Approx(114.0f));
}

TEST_CASE("crop_box pads 1.25 and fixes aspect 3:4") {
  auto b = chaos::crop_box({100, 100, 200, 400});
  REQUIRE(b.cx == Approx(150.0f));
  REQUIRE(b.cy == Approx(250.0f));
  REQUIRE(b.h == Approx(375.0f));
  REQUIRE(b.w == Approx(375.0f * 192.0f / 256.0f));

  auto wide = chaos::crop_box({0, 0, 400, 100});  // too wide: height grows instead
  REQUIRE(wide.w == Approx(500.0f));
  REQUIRE(wide.h == Approx(500.0f * 256.0f / 192.0f));
}

TEST_CASE("affine_crop samples the box centre into the crop centre") {
  const int w = 200, h = 300;
  std::vector<std::uint8_t> rgb(static_cast<size_t>(w) * h * 3, 0);
  auto set = [&](int x, int y, std::uint8_t v) {
    for (int c = 0; c < 3; ++c) rgb[(static_cast<size_t>(y) * w + x) * 3 + c] = v;
  };
  set(100, 150, 255);
  chaos::CropBox box{100, 150, 96, 128};  // 1 source pixel = 2 crop pixels
  auto crop = chaos::affine_crop_rgb({rgb.data(), w, h}, box);
  REQUIRE(crop.size() == 3u * 256u * 192u);
  const size_t centre = 128 * 192 + 96;
  REQUIRE(crop[centre] == Approx((255.0f - 123.675f) / 58.395f));  // R plane, normalised
  REQUIRE(*std::max_element(crop.begin(), crop.begin() + 256 * 192) == crop[centre]);
  // Outside the image is 0 before normalisation.
  auto far = chaos::affine_crop_rgb({rgb.data(), w, h}, chaos::CropBox{-1000, -1000, 96, 128});
  REQUIRE(far[0] == Approx(-123.675f / 58.395f));
}

TEST_CASE("decode_simcc maps argmax bins back to image pixels") {
  std::vector<float> sx(26 * 384, 0.0f), sy(26 * 512, 0.0f);
  sx[192] = 1.0f;  // joint 0
  sy[256] = 1.0f;
  chaos::CropBox box{300, 400, 150, 200};
  auto kp = chaos::decode_simcc(sx, sy, box);
  REQUIRE(kp[0].x == Approx(300.0f));
  REQUIRE(kp[0].y == Approx(400.0f));
  REQUIRE(kp[0].score == Approx(1.0f));
  REQUIRE(kp[1].x == -1.0f);
  REQUIRE(kp[1].y == -1.0f);
  REQUIRE(kp[1].score == 0.0f);
}
