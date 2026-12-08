#include "project/session.h"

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

}  // namespace

std::unique_ptr<Command> make_clear_subject(SessionModel& m) { return std::make_unique<ClearSubject>(m); }

std::unique_ptr<Command> make_set_subject_height(SessionModel& m, float metres) {
  return std::make_unique<SetSubjectHeight>(m, metres);
}

std::unique_ptr<Command> make_select_subject(SessionModel& m, SubjectChoice c) {
  return std::make_unique<SelectSubject>(m, c);
}

CommandRegistry make_session_registry(SessionModel& m) {
  CommandRegistry reg;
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
  return reg;
}

}  // namespace chaos
