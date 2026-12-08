#pragma once

#include "core/error.h"
#include "core/image.h"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace chaos {

struct VideoFrame {
  double time_s;  // from the clip start, from presentation timestamps (VFR safe)
  int width;
  int height;
  std::vector<std::uint8_t> rgb;  // RGB24, upright

  ImageView view() const { return {rgb.data(), width, height}; }
};

struct VideoInfo {
  int width;  // after rotation
  int height;
  double duration_s;  // 0 if the container does not say
  std::string codec;
  int rotation_deg;  // 0, 90, 180 or 270, already applied to frames
};

struct DecodeOptions {
  bool hardware = true;  // try VideoToolbox, fall back to software
};

// Decodes the best video stream of a file (or a single image) frame by frame.
class VideoDecoder {
 public:
  static Result<std::unique_ptr<VideoDecoder>> open(const std::filesystem::path& path, DecodeOptions opt = {});
  ~VideoDecoder();
  VideoDecoder(const VideoDecoder&) = delete;
  VideoDecoder& operator=(const VideoDecoder&) = delete;

  const VideoInfo& info() const { return info_; }
  // nullopt at end of stream. Corrupt packets are skipped and counted, never returned as errors.
  Result<std::optional<VideoFrame>> next();
  int gap_count() const { return gaps_; }

 private:
  struct Impl;
  VideoDecoder() = default;

  std::unique_ptr<Impl> impl_;
  VideoInfo info_{};
  int gaps_ = 0;
};

}  // namespace chaos
