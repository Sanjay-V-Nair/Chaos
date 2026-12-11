#include "asf_amc.h"

#include "core/file_io.h"

#include <array>
#include <cctype>
#include <charconv>
#include <numbers>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace chaos {
namespace {

std::unexpected<Error> bad(std::string message) {
  return std::unexpected(make_error(Errc::invalid_argument, "asf/amc: " + std::move(message)));
}

struct AsfBone {
  std::string name;
  Vec3 direction{};
  float length = 0;
  Quat c{};                        // axis frame
  std::vector<std::string> dofs;   // AMC value order: rx ry rz (others are read and ignored)
  std::vector<std::size_t> children;
};

Quat euler_zyx(double x, double y, double z) {  // Rz · Ry · Rx, degrees
  constexpr double k = std::numbers::pi / 180;
  return axis_angle({0, 0, 1}, static_cast<float>(z * k)) * axis_angle({0, 1, 0}, static_cast<float>(y * k)) *
         axis_angle({1, 0, 0}, static_cast<float>(x * k));
}

std::vector<std::string> words(const std::string& line) {
  std::istringstream in(line);
  std::vector<std::string> w;
  for (std::string s; in >> s;) w.push_back(s);
  return w;
}

bool num(const std::string& s, double& out) {
  auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
  return ec == std::errc{} && p == s.data() + s.size();
}

std::string lower(std::string s) {
  for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  return s;
}

}  // namespace

Result<Clip> parse_asf_amc(std::string_view asf, std::string_view amc, float unit_to_m, double rate_hz) {
  std::vector<AsfBone> bones{{.name = "root"}};
  bones[0].dofs = {"tx", "ty", "tz", "rx", "ry", "rz"};
  Vec3 root_position{};
  std::unordered_map<std::string, std::size_t> index{{"root", 0}};
  std::istringstream in{std::string(asf)};
  std::string section, line;
  AsfBone* current = nullptr;
  while (std::getline(in, line)) {
    const auto w = words(line);
    if (w.empty() || w[0][0] == '#') continue;
    if (w[0][0] == ':') {
      section = w[0];
      current = nullptr;
      continue;
    }
    const auto vec = [&](std::size_t from, Vec3& out) {
      double x, y, z;
      if (w.size() < from + 3 || !num(w[from], x) || !num(w[from + 1], y) || !num(w[from + 2], z)) return false;
      out = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
      return true;
    };
    if (section == ":root") {
      Vec3 v;
      if (w[0] == "order") bones[0].dofs.assign(w.begin() + 1, w.end());
      else if (w[0] == "position" && vec(1, v)) root_position = v;
      else if (w[0] == "orientation" && vec(1, v)) bones[0].c = euler_zyx(v.x, v.y, v.z);
      for (auto& d : bones[0].dofs) d = lower(d);
    } else if (section == ":bonedata") {
      if (w[0] == "begin") {
        bones.emplace_back();
        current = &bones.back();
      } else if (!current) {
        return bad("bone data outside begin/end");
      } else if (w[0] == "end") {
        if (current->name.empty() || index.contains(current->name)) return bad("bone without a unique name");
        index[current->name] = bones.size() - 1;
        current = nullptr;
      } else if (w[0] == "name" && w.size() > 1) {
        current->name = w[1];
      } else if (w[0] == "direction") {
        if (!vec(1, current->direction)) return bad("bad direction");
      } else if (w[0] == "length") {
        double l;
        if (w.size() < 2 || !num(w[1], l)) return bad("bad length");
        current->length = static_cast<float>(l);
      } else if (w[0] == "axis") {
        Vec3 a;
        if (!vec(1, a)) return bad("bad axis");
        current->c = euler_zyx(a.x, a.y, a.z);
      } else if (w[0] == "dof") {
        current->dofs.assign(w.begin() + 1, w.end());
      }
    } else if (section == ":hierarchy") {
      if (w[0] == "begin" || w[0] == "end") continue;
      const auto p = index.find(w[0]);
      if (p == index.end()) return bad("unknown parent " + w[0]);
      for (std::size_t i = 1; i < w.size(); ++i) {
        const auto ch = index.find(w[i]);
        if (ch == index.end() || ch->second == 0) return bad("unknown child " + w[i]);
        bones[p->second].children.push_back(ch->second);
      }
    }
  }

  // Clip order: depth-first from the root, so parents come first.
  Clip c;
  std::vector<std::size_t> order;
  std::vector<std::int16_t> clip_parent;
  std::vector<int> clip_of(bones.size(), -1);
  std::vector<std::pair<std::size_t, int>> stack{{0, -1}};
  while (!stack.empty()) {
    const auto [b, parent] = stack.back();
    stack.pop_back();
    if (clip_of[b] >= 0) return bad("bone listed twice in the hierarchy");
    clip_of[b] = static_cast<int>(order.size());
    order.push_back(b);
    clip_parent.push_back(static_cast<std::int16_t>(parent));
    for (auto it = bones[b].children.rbegin(); it != bones[b].children.rend(); ++it) stack.push_back({*it, clip_of[b]});
  }
  for (std::size_t i = 0; i < order.size(); ++i) {
    const AsfBone& b = bones[order[i]];
    c.bone_names.push_back(b.name);
    c.parents.push_back(clip_parent[i]);
    if (i == 0) {
      c.offsets.push_back(root_position * unit_to_m);
    } else {
      const AsfBone& p = bones[order[static_cast<std::size_t>(clip_parent[i])]];
      c.offsets.push_back(p.direction * (p.length * unit_to_m));  // starts at the parent's end
    }
  }
  c.rate_hz = rate_hz;

  // AMC: a frame number line, then "<bone> <values in dof order>" lines.
  const std::size_t n = order.size();
  std::vector<std::array<double, 6>> values(bones.size());  // tx ty tz rx ry rz
  const auto flush = [&] {
    c.root.push_back(Vec3{static_cast<float>(values[0][0]), static_cast<float>(values[0][1]), static_cast<float>(values[0][2])} *
                     unit_to_m);
    for (std::size_t i = 0; i < n; ++i) {
      const AsfBone& b = bones[order[i]];
      const auto& v = values[order[i]];
      c.rotations.push_back(normalize(b.c * euler_zyx(v[3], v[4], v[5]) * conjugate(b.c)));
    }
  };
  std::istringstream motion{std::string(amc)};
  bool in_frame = false;
  while (std::getline(motion, line)) {
    const auto w = words(line);
    if (w.empty() || w[0][0] == '#' || w[0][0] == ':') continue;
    double frame;
    if (w.size() == 1 && num(w[0], frame)) {
      if (in_frame) flush();
      in_frame = true;
      continue;
    }
    const auto it = index.find(w[0]);
    if (!in_frame || it == index.end()) return bad("unknown bone or data before the first frame: " + w[0]);
    const AsfBone& b = bones[it->second];
    if (w.size() != b.dofs.size() + 1) return bad("wrong value count for " + w[0]);
    for (std::size_t k = 0; k < b.dofs.size(); ++k) {
      double v;
      if (!num(w[k + 1], v)) return bad("bad value for " + w[0]);
      static constexpr std::array<std::string_view, 6> kSlots{"tx", "ty", "tz", "rx", "ry", "rz"};
      for (std::size_t s = 0; s < kSlots.size(); ++s)
        if (lower(b.dofs[k]) == kSlots[s]) values[it->second][s] = v;
    }
  }
  if (in_frame) flush();
  c.confidence.assign(c.rotations.size(), 1.0f);
  c.contacts.assign(c.root.size(), 0);
  if (auto ok = validate_clip(c); !ok) return std::unexpected(ok.error());
  return c;
}

Result<Clip> load_amc(const std::filesystem::path& amc, float unit_to_m, double rate_hz) {
  const std::string stem = amc.stem().string();
  const std::filesystem::path asf = amc.parent_path() / (stem.substr(0, stem.find('_')) + ".asf");
  auto a = read_file(asf);
  if (!a) return std::unexpected(a.error());
  auto m = read_file(amc);
  if (!m) return std::unexpected(m.error());
  const auto text = [](const std::vector<std::byte>& b) { return std::string_view(reinterpret_cast<const char*>(b.data()), b.size()); };
  return parse_asf_amc(text(*a), text(*m), unit_to_m, rate_hz);
}

}  // namespace chaos
