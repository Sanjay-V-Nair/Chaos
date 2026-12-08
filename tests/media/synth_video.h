#pragma once

#include <filesystem>
#include <span>

namespace chaos::test {

// Writes an MPEG-4 .mp4 with one grey frame per time; frame i has luma 20 + 20*i, except a white
// band (luma 235) over the top 8 rows that shows orientation. `rotation_deg` is clockwise, as phones store it.
// Every frame is a keyframe. A non-zero rotation adds display-matrix side data.
void write_test_video(const std::filesystem::path& path, int width, int height, std::span<const double> times_s,
                      int rotation_deg = 0);

}  // namespace chaos::test
