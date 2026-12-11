#include "bvh.h"

#include "core/file_io.h"

#include <cctype>
#include <charconv>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace chaos {
namespace {

std::unexpected<Error> bad(std::string message) {
  return std::unexpected(make_error(Errc::invalid_argument, "bvh: " + std::move(message)));
}

class Tokens {
 public:
  explicit Tokens(std::string_view s) : s_(s) {}
  std::string_view next() {
    while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) ++pos_;
    const std::size_t start = pos_;
    while (pos_ < s_.size() && !std::isspace(static_cast<unsigned char>(s_[pos_]))) ++pos_;
    return s_.substr(start, pos_ - start);
  }
  bool number(double& out) {
    const std::string_view t = next();
    auto [p, ec] = std::from_chars(t.data(), t.data() + t.size(), out);
    return !t.empty() && ec == std::errc{} && p == t.data() + t.size();
  }

 private:
  std::string_view s_;
  std::size_t pos_ = 0;
};

enum class Channel { px, py, pz, rx, ry, rz };

struct Joint {
  std::vector<Channel> channels;
};

}  // namespace

Result<Clip> parse_bvh(std::string_view text, float unit_to_m) {
  Tokens t(text);
  if (t.next() != "HIERARCHY") return bad("missing HIERARCHY");
  Clip c;
  std::vector<Joint> joints;
  std::vector<int> stack;  // open joints; -1 marks an End Site block
  int pending = -2;        // joint whose '{' comes next; -1 = End Site
  for (std::string_view tok = t.next(); tok != "MOTION"; tok = t.next()) {
    if (tok.empty()) return bad("missing MOTION");
    if (tok == "ROOT" || tok == "JOINT") {
      const int parent = stack.empty() ? -1 : stack.back();
      if (tok == "JOINT" && parent < 0) return bad("JOINT outside a joint");
      c.bone_names.emplace_back(t.next());
      c.parents.push_back(static_cast<std::int16_t>(tok == "ROOT" ? -1 : parent));
      c.offsets.push_back({});
      joints.emplace_back();
      pending = static_cast<int>(joints.size()) - 1;
    } else if (tok == "End") {
      t.next();  // "Site"
      pending = -1;
    } else if (tok == "{") {
      if (pending == -2) return bad("unexpected {");
      stack.push_back(pending);
      pending = -2;
    } else if (tok == "}") {
      if (stack.empty()) return bad("unbalanced }");
      stack.pop_back();
    } else if (tok == "OFFSET") {
      double x, y, z;
      if (!t.number(x) || !t.number(y) || !t.number(z)) return bad("bad OFFSET");
      if (!stack.empty() && stack.back() >= 0)
        c.offsets[static_cast<std::size_t>(stack.back())] =
            Vec3{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)} * unit_to_m;
    } else if (tok == "CHANNELS") {
      double n;
      if (stack.empty() || stack.back() < 0 || !t.number(n) || n < 0 || n > 6) return bad("bad CHANNELS");
      auto& ch = joints[static_cast<std::size_t>(stack.back())].channels;
      for (int i = 0; i < static_cast<int>(n); ++i) {
        const std::string_view name = t.next();
        if (name == "Xposition") ch.push_back(Channel::px);
        else if (name == "Yposition") ch.push_back(Channel::py);
        else if (name == "Zposition") ch.push_back(Channel::pz);
        else if (name == "Xrotation") ch.push_back(Channel::rx);
        else if (name == "Yrotation") ch.push_back(Channel::ry);
        else if (name == "Zrotation") ch.push_back(Channel::rz);
        else return bad("unknown channel " + std::string(name));
      }
    } else {
      return bad("unexpected token " + std::string(tok));
    }
  }
  if (joints.empty() || !stack.empty()) return bad("no joints or unbalanced braces");
  double frames, frame_time;
  if (t.next() != "Frames:" || !t.number(frames) || frames < 0 || t.next() != "Frame" || t.next() != "Time:" ||
      !t.number(frame_time) || !(frame_time > 0))
    return bad("bad MOTION header");
  c.rate_hz = 1 / frame_time;
  const std::size_t bones = joints.size(), n = static_cast<std::size_t>(frames);
  constexpr double kDeg = std::numbers::pi / 180;
  for (std::size_t f = 0; f < n; ++f) {
    Vec3 root = c.offsets[0];
    for (std::size_t b = 0; b < bones; ++b) {
      Quat q{};
      for (Channel ch : joints[b].channels) {
        double v;
        if (!t.number(v)) return bad("motion data ends early");
        const auto rot = [&](Vec3 axis) { q = q * axis_angle(axis, static_cast<float>(v * kDeg)); };
        if (ch == Channel::rx) rot({1, 0, 0});
        else if (ch == Channel::ry) rot({0, 1, 0});
        else if (ch == Channel::rz) rot({0, 0, 1});
        else if (b == 0) {
          const float m = static_cast<float>(v) * unit_to_m;
          (ch == Channel::px ? root.x : ch == Channel::py ? root.y : root.z) += m;
        }
      }
      c.rotations.push_back(normalize(q));
    }
    c.root.push_back(root);
  }
  c.confidence.assign(n * bones, 1.0f);
  c.contacts.assign(n, 0);
  if (auto ok = validate_clip(c); !ok) return std::unexpected(ok.error());
  return c;
}

Result<Clip> load_bvh(const std::filesystem::path& path, float unit_to_m) {
  auto bytes = read_file(path);
  if (!bytes) return std::unexpected(bytes.error());
  return parse_bvh(std::string_view(reinterpret_cast<const char*>(bytes->data()), bytes->size()), unit_to_m);
}

}  // namespace chaos
