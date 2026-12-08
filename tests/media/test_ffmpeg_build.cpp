extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}

#include <catch2/catch_test_macros.hpp>

#include <string_view>

TEST_CASE("FFmpeg is the LGPL build") {
  REQUIRE(std::string_view(avcodec_license()).starts_with("LGPL"));
  REQUIRE(std::string_view(avformat_license()).starts_with("LGPL"));
  REQUIRE(std::string_view(avcodec_configuration()).find("--enable-gpl") == std::string_view::npos);
  REQUIRE(avcodec_find_decoder(AV_CODEC_ID_H264) != nullptr);
  REQUIRE(avcodec_find_encoder(AV_CODEC_ID_MPEG4) != nullptr);  // used by test fixtures
}
