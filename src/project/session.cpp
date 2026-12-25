#include "project/session.h"

#include <algorithm>
#include <charconv>

#include <charconv>
#include <string>

namespace chaos {
namespace {

std::unexpected<Error> bad(std::string_view name, std::string_view params) {
  return std::unexpected(make_error(Errc::invalid_argument, std::string(name) + ": bad params '" + std::string(params) + "'"));
}

template <class T>
bool parse_whole(std::string_view s, T& out) {
  auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
  return ec == std::errc{} && p == s.data() + s.size();
}

class SetSubjectHeight : public Command {
 public:
  SetSubjectHeight(SessionModel& m, float metres) : m_(m), new_(metres) {}
  std::string_view name() const override { return "set_subject_height"; }
  std::string params() const override {
    char buf[32];
    auto [p, ec] = std::to_chars(buf, buf + sizeof(buf), new_);  // shortest round-trip form
    return std::string(buf, p);
  }
  Result<void> apply() override {
    if (!(new_ >= kMinSubjectHeight && new_ <= kMaxSubjectHeight))
      return std::unexpected(make_error(Errc::invalid_argument, "subject height must be between 0.5 and 2.5 m"));
    old_ = m_.subject_height_m;
    m_.subject_height_m = new_;
    return {};
  }
  void revert() override { m_.subject_height_m = old_; }

 private:
  SessionModel& m_;
  float new_;
  float old_ = 0;
};

class SelectSubject : public Command {
 public:
  SelectSubject(SessionModel& m, SubjectChoice c) : m_(m), new_(c) {}
  std::string_view name() const override { return "select_subject"; }
  std::string params() const override { return std::to_string(new_.frame) + " " + std::to_string(new_.index); }
  Result<void> apply() override {
    old_ = m_.subject;
    m_.subject = new_;
    return {};
  }
  void revert() override { m_.subject = old_; }

 private:
  SessionModel& m_;
  SubjectChoice new_;
  std::optional<SubjectChoice> old_;
};

// Forgets the subject choice, e.g. after new detections made its (frame, index) meaningless.
class ClearSubject : public Command {
 public:
  explicit ClearSubject(SessionModel& m) : m_(m) {}
  std::string_view name() const override { return "clear_subject"; }
  std::string params() const override { return {}; }
  Result<void> apply() override {
    old_ = m_.subject;
    m_.subject.reset();
    return {};
  }
  void revert() override { m_.subject = old_; }

 private:
  SessionModel& m_;
  std::optional<SubjectChoice> old_;
};

class SetContact : public Command {
 public:
  SetContact(SessionModel& m, ContactOverride o) : m_(m), o_(o) {}
  std::string_view name() const override { return "set_contact"; }
  std::string params() const override {
    return std::string(o_.foot == Foot::left ? "L " : "R ") + std::to_string(o_.first) + " " +
           std::to_string(o_.last) + (o_.planted ? " 1" : " 0");
  }
  Result<void> apply() override {
    if (o_.first > o_.last) return std::unexpected(make_error(Errc::invalid_argument, "set_contact: first > last"));
    m_.contact_overrides.push_back(o_);
    return {};
  }
  void revert() override { m_.contact_overrides.pop_back(); }

 private:
  SessionModel& m_;
  ContactOverride o_;
};

class SetRig : public Command {
 public:
  SetRig(SessionModel& m, std::string path) : m_(m), new_(std::move(path)) {}
  std::string_view name() const override { return "set_rig"; }
  std::string params() const override { return new_; }
  Result<void> apply() override {
    old_path_ = std::exchange(m_.rig_path, new_);
    old_fixes_ = std::exchange(m_.bone_fixes, {});
    old_materials_ = std::exchange(m_.material_overrides, {});
    return {};
  }
  void revert() override {
    m_.rig_path = old_path_;
    m_.bone_fixes = old_fixes_;
    m_.material_overrides = old_materials_;
  }

 private:
  SessionModel& m_;
  std::string new_, old_path_;
  std::vector<BoneFix> old_fixes_;
  std::vector<MaterialOverride> old_materials_;
};

// Texture or colour override of one material; both share the material's single entry.
class SetMaterial : public Command {
 public:
  SetMaterial(SessionModel& m, std::string material, std::optional<std::string> texture, std::optional<Vec3> color)
      : m_(m), material_(std::move(material)), texture_(std::move(texture)), color_(color) {}
  std::string_view name() const override { return texture_ ? "set_material_texture" : "set_material_color"; }
  std::string params() const override {
    if (texture_) return material_ + "\t" + (texture_->empty() ? "-" : *texture_);
    std::string out = material_ + "\t";
    for (int i = 0; i < 3; ++i) {
      char buf[32];
      auto [p, ec] = std::to_chars(buf, buf + sizeof buf, i == 0 ? color_->x : i == 1 ? color_->y : color_->z);
      out += std::string(buf, p) + (i < 2 ? " " : "");
    }
    return out;
  }
  Result<void> apply() override {
    // The log line is name, tab, value: an empty name or a tab in it would not read back.
    if (material_.empty() || material_.find('\t') != std::string::npos)
      return std::unexpected(make_error(Errc::invalid_argument, "material name is empty or has a tab: cannot be logged"));
    old_ = m_.material_overrides;
    auto it = std::find_if(m_.material_overrides.begin(), m_.material_overrides.end(),
                           [&](const MaterialOverride& o) { return o.material == material_; });
    if (it == m_.material_overrides.end()) it = m_.material_overrides.insert(it, MaterialOverride{material_, {}, {}});
    if (texture_) it->texture = texture_;
    if (color_) it->color = color_;
    return {};
  }
  void revert() override { m_.material_overrides = old_; }

 private:
  SessionModel& m_;
  std::string material_;
  std::optional<std::string> texture_;
  std::optional<Vec3> color_;
  std::vector<MaterialOverride> old_;
};

// "<material>\t<rest>" with both parts non-empty.
std::optional<std::pair<std::string_view, std::string_view>> split_material(std::string_view params) {
  const auto tab = params.find('\t');
  if (tab == std::string_view::npos || tab == 0 || tab + 1 == params.size()) return std::nullopt;
  return std::pair{params.substr(0, tab), params.substr(tab + 1)};
}

class MapBone : public Command {
 public:
  MapBone(SessionModel& m, BoneFix fix) : m_(m), fix_(std::move(fix)) {}
  std::string_view name() const override { return "map_bone"; }
  std::string params() const override {
    return std::string(kBoneNames[static_cast<std::size_t>(fix_.bone)]) + " " + (fix_.rig_name.empty() ? "-" : fix_.rig_name);
  }
  Result<void> apply() override {
    if (fix_.bone < 0 || fix_.bone >= kBoneCount) return std::unexpected(make_error(Errc::invalid_argument, "map_bone: unknown canonical bone"));
    old_ = m_.bone_fixes;
    const auto it = std::find_if(m_.bone_fixes.begin(), m_.bone_fixes.end(), [&](const BoneFix& f) { return f.bone == fix_.bone; });
    if (it != m_.bone_fixes.end()) *it = fix_;
    else m_.bone_fixes.push_back(fix_);
    return {};
  }
  void revert() override { m_.bone_fixes = old_; }

 private:
  SessionModel& m_;
  BoneFix fix_;
  std::vector<BoneFix> old_;
};

}  // namespace

std::unique_ptr<Command> make_set_rig(SessionModel& m, std::string path) { return std::make_unique<SetRig>(m, std::move(path)); }
std::unique_ptr<Command> make_map_bone(SessionModel& m, BoneFix fix) { return std::make_unique<MapBone>(m, std::move(fix)); }
std::unique_ptr<Command> make_set_material_texture(SessionModel& m, std::string material, std::string path) {
  return std::make_unique<SetMaterial>(m, std::move(material), std::move(path), std::nullopt);
}
std::unique_ptr<Command> make_set_material_color(SessionModel& m, std::string material, Vec3 rgb) {
  return std::make_unique<SetMaterial>(m, std::move(material), std::nullopt, rgb);
}

class SetFullBody : public Command {
 public:
  SetFullBody(SessionModel& m, bool on) : m_(m), new_(on) {}
  std::string_view name() const override { return "set_full_body"; }
  std::string params() const override { return new_ ? "1" : "0"; }
  Result<void> apply() override {
    old_ = m_.full_body;
    m_.full_body = new_;
    return {};
  }
  void revert() override { m_.full_body = old_; }

 private:
  SessionModel& m_;
  bool new_, old_ = false;
};

class SetRefine : public Command {
 public:
  SetRefine(SessionModel& m, bool on) : m_(m), new_(on) {}
  std::string_view name() const override { return "set_refine"; }
  std::string params() const override { return new_ ? "1" : "0"; }
  Result<void> apply() override {
    old_ = m_.refine;
    m_.refine = new_;
    return {};
  }
  void revert() override { m_.refine = old_; }

 private:
  SessionModel& m_;
  bool new_, old_ = false;
};

class SetHoldDeg : public Command {
 public:
  SetHoldDeg(SessionModel& m, float deg) : m_(m), new_(deg) {}
  std::string_view name() const override { return "set_hold_deg"; }
  std::string params() const override {
    char buf[32];
    auto [p, ec] = std::to_chars(buf, buf + sizeof(buf), new_);
    return std::string(buf, p);
  }
  Result<void> apply() override {
    if (!(new_ >= 0 && new_ <= kMaxHoldDeg))
      return std::unexpected(make_error(Errc::invalid_argument, "hold limit must be between 0 and 20 degrees"));
    old_ = m_.hold_deg;
    m_.hold_deg = new_;
    return {};
  }
  void revert() override { m_.hold_deg = old_; }

 private:
  SessionModel& m_;
  float new_, old_ = kHoldDeg;
};

// Replaces the whole box list; old list kept for undo.
class SetSubjectBoxes : public Command {
 public:
  SetSubjectBoxes(SessionModel& m, std::optional<SubjectBox> add) : m_(m), add_(add) {}
  std::string_view name() const override { return add_ ? "add_subject_box" : "clear_subject_boxes"; }
  std::string params() const override {
    if (!add_) return {};
    std::string out = std::to_string(add_->frame);
    for (float v : add_->box) {
      char buf[32];
      auto [end, ec] = std::to_chars(buf, buf + sizeof buf, v);
      out += ' ' + std::string(buf, end);
    }
    return out;
  }
  Result<void> apply() override {
    old_ = m_.subject_boxes;
    if (!add_) {
      m_.subject_boxes.clear();
      return {};
    }
    auto& v = m_.subject_boxes;
    auto it = std::lower_bound(v.begin(), v.end(), add_->frame, [](const SubjectBox& b, std::uint32_t f) { return b.frame < f; });
    if (it != v.end() && it->frame == add_->frame) *it = *add_;
    else v.insert(it, *add_);
    return {};
  }
  void revert() override { m_.subject_boxes = old_; }

 private:
  SessionModel& m_;
  std::optional<SubjectBox> add_;
  std::vector<SubjectBox> old_;
};

std::unique_ptr<Command> make_add_subject_box(SessionModel& m, SubjectBox b) { return std::make_unique<SetSubjectBoxes>(m, b); }
std::unique_ptr<Command> make_clear_subject_boxes(SessionModel& m) {
  return std::make_unique<SetSubjectBoxes>(m, std::nullopt);
}

std::optional<std::array<float, 4>> box_at(std::span<const SubjectBox> keys, std::uint32_t frame) {
  if (keys.empty() || frame < keys.front().frame || frame > keys.back().frame) return std::nullopt;
  size_t i = 0;
  while (i + 1 < keys.size() && keys[i + 1].frame <= frame) ++i;
  if (keys[i].frame == frame || i + 1 == keys.size()) return keys[i].box;
  const float u = static_cast<float>(frame - keys[i].frame) / static_cast<float>(keys[i + 1].frame - keys[i].frame);
  std::array<float, 4> out{};
  for (int k = 0; k < 4; ++k) out[k] = keys[i].box[k] + (keys[i + 1].box[k] - keys[i].box[k]) * u;
  return out;
}

std::unique_ptr<Command> make_set_full_body(SessionModel& m, bool on) { return std::make_unique<SetFullBody>(m, on); }
std::unique_ptr<Command> make_set_refine(SessionModel& m, bool on) { return std::make_unique<SetRefine>(m, on); }
std::unique_ptr<Command> make_set_hold_deg(SessionModel& m, float deg) { return std::make_unique<SetHoldDeg>(m, deg); }

std::unique_ptr<Command> make_set_contact(SessionModel& m, ContactOverride o) {
  return std::make_unique<SetContact>(m, o);
}

std::unique_ptr<Command> make_clear_subject(SessionModel& m) { return std::make_unique<ClearSubject>(m); }

std::unique_ptr<Command> make_set_subject_height(SessionModel& m, float metres) {
  return std::make_unique<SetSubjectHeight>(m, metres);
}

std::unique_ptr<Command> make_select_subject(SessionModel& m, SubjectChoice c) {
  return std::make_unique<SelectSubject>(m, c);
}

CommandRegistry make_session_registry(SessionModel& m) {
  CommandRegistry reg;
  reg.add("set_rig", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    return make_set_rig(m, std::string(params));
  });
  reg.add("map_bone", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    const auto space = params.find(' ');
    if (space == std::string_view::npos || space + 1 == params.size()) return bad("map_bone", params);
    const auto bone = std::find(kBoneNames.begin(), kBoneNames.end(), params.substr(0, space));
    if (bone == kBoneNames.end()) return bad("map_bone", params);
    const std::string_view rig = params.substr(space + 1);
    return make_map_bone(m, {static_cast<int>(bone - kBoneNames.begin()), rig == "-" ? std::string() : std::string(rig)});
  });
  reg.add("set_material_texture", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    const auto parts = split_material(params);
    if (!parts) return bad("set_material_texture", params);
    return make_set_material_texture(m, std::string(parts->first), parts->second == "-" ? std::string() : std::string(parts->second));
  });
  reg.add("set_material_color", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    const auto parts = split_material(params);
    if (!parts) return bad("set_material_color", params);
    std::array<float, 3> c{};
    std::string_view rest = parts->second;
    for (std::size_t i = 0; i < 3; ++i) {
      const auto space = rest.find(' ');
      if ((i < 2) != (space != std::string_view::npos)) return bad("set_material_color", params);
      if (!parse_whole(rest.substr(0, space), c[i]) || !(c[i] >= 0 && c[i] <= 1)) return bad("set_material_color", params);
      rest = i < 2 ? rest.substr(space + 1) : std::string_view();
    }
    return make_set_material_color(m, std::string(parts->first), {c[0], c[1], c[2]});
  });
  reg.add("set_subject_height", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    float v = 0;
    if (!parse_whole(params, v) || !(v >= kMinSubjectHeight && v <= kMaxSubjectHeight))
      return bad("set_subject_height", params);
    return make_set_subject_height(m, v);
  });
  reg.add("select_subject", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    const size_t space = params.find(' ');
    SubjectChoice c{};
    if (space == std::string_view::npos || !parse_whole(params.substr(0, space), c.frame) ||
        !parse_whole(params.substr(space + 1), c.index))
      return bad("select_subject", params);
    return make_select_subject(m, c);
  });
  reg.add("clear_subject", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    if (!params.empty()) return bad("clear_subject", params);
    return make_clear_subject(m);
  });
  reg.add("set_contact", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    // "<L|R> <first> <last> <0|1>"
    if (params.size() < 2 || (params[0] != 'L' && params[0] != 'R') || params[1] != ' ') return bad("set_contact", params);
    const std::string_view rest = params.substr(2);
    const size_t s1 = rest.find(' '), s2 = rest.rfind(' ');
    ContactOverride o{params[0] == 'L' ? Foot::left : Foot::right, 0, 0, false};
    const std::string_view flag = s2 == std::string_view::npos ? "" : rest.substr(s2 + 1);
    if (s1 == std::string_view::npos || s1 == s2 || !parse_whole(rest.substr(0, s1), o.first) ||
        !parse_whole(rest.substr(s1 + 1, s2 - s1 - 1), o.last) || (flag != "0" && flag != "1") || o.first > o.last)
      return bad("set_contact", params);
    o.planted = flag == "1";
    return make_set_contact(m, o);
  });
  reg.add("add_subject_box", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    SubjectBox b{};
    std::string_view rest = params;
    auto next = [&rest]() {
      const size_t sp = rest.find(' ');
      const std::string_view tok = rest.substr(0, sp);
      rest = sp == std::string_view::npos ? std::string_view{} : rest.substr(sp + 1);
      return tok;
    };
    bool ok = parse_whole(next(), b.frame);
    for (float& v : b.box) ok = ok && parse_whole(next(), v);
    if (!ok || !rest.empty() || !(b.box[2] > b.box[0] && b.box[3] > b.box[1])) return bad("add_subject_box", params);
    return make_add_subject_box(m, b);
  });
  reg.add("clear_subject_boxes", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    if (!params.empty()) return bad("clear_subject_boxes", params);
    return make_clear_subject_boxes(m);
  });
  reg.add("set_full_body", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    if (params != "0" && params != "1") return bad("set_full_body", params);
    return make_set_full_body(m, params == "1");
  });
  reg.add("set_refine", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    if (params != "0" && params != "1") return bad("set_refine", params);
    return make_set_refine(m, params == "1");
  });
  reg.add("set_hold_deg", [&m](std::string_view params) -> Result<std::unique_ptr<Command>> {
    float v = 0;
    if (!parse_whole(params, v) || !(v >= 0 && v <= kMaxHoldDeg)) return bad("set_hold_deg", params);
    return make_set_hold_deg(m, v);
  });
  return reg;
}

}  // namespace chaos
