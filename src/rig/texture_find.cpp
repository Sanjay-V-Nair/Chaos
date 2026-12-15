#include "rig/texture_find.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <system_error>

namespace chaos {
namespace {

namespace fs = std::filesystem;

constexpr int kMaxDepth = 3;
constexpr std::size_t kMaxEntries = 10'000;
constexpr std::array<std::string_view, 8> kImageExtensions{".png", ".jpg", ".jpeg", ".tga", ".tif", ".tiff", ".psd", ".bmp"};

std::string lower(std::string_view s) {
  std::string out(s);
  std::ranges::transform(out, out.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return out;
}

// Regular files under dir, shallowest first (dir itself is depth 0), bounded by kMaxDepth and kMaxEntries.
std::vector<fs::path> files_by_depth(const fs::path& dir) {
  std::vector<fs::path> level{dir}, files;
  std::size_t seen = 0;
  for (int depth = 0; depth <= kMaxDepth && !level.empty(); ++depth) {
    std::vector<fs::path> next, here;
    for (const fs::path& d : level) {
      std::error_code ec;
      for (fs::directory_iterator it(d, fs::directory_options::skip_permission_denied, ec), end; !ec && it != end; it.increment(ec)) {
        if (++seen > kMaxEntries) break;
        std::error_code tec;
        if (it->is_directory(tec)) next.push_back(it->path());
        else if (it->is_regular_file(tec)) here.push_back(it->path());
      }
    }
    std::ranges::sort(here);
    files.insert(files.end(), here.begin(), here.end());
    std::ranges::sort(next);
    level = std::move(next);
  }
  return files;
}

}  // namespace

std::string texture_file_name(std::string_view fbx_path) {
  const auto cut = fbx_path.find_last_of("\\/");
  return std::string(cut == std::string_view::npos ? fbx_path : fbx_path.substr(cut + 1));
}

std::optional<fs::path> find_texture(const fs::path& fbx_dir, std::string_view file_name) {
  if (file_name.empty()) return std::nullopt;
  const std::string want = lower(file_name);
  for (const fs::path& f : files_by_depth(fbx_dir))
    if (lower(f.filename().string()) == want) return f;
  return std::nullopt;
}

std::vector<fs::path> texture_candidates(const fs::path& fbx_dir) {
  std::vector<fs::path> out;
  for (const fs::path& f : files_by_depth(fbx_dir))
    if (std::ranges::find(kImageExtensions, lower(f.extension().string())) != kImageExtensions.end()) out.push_back(f);
  std::ranges::sort(out);
  return out;
}

}  // namespace chaos
