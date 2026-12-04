// The box of tests/test_native_json.py (CONTRACT §15 A69): JSON-text ports. `plan` (a JointCommandSequence as its
// JSON) is echoed on `echo`, as it came, and `status` (a plain dataclass, tests/native_json_parts.py:Status) says how
// many plans arrived and how long the last one's text was. The kHash values come from json_hashes.hpp, written by the
// test from like_keras.codec.json_hash, so a wrong name is refused by the port check, never silently accepted.
#include <like_keras/lk.hpp>

#include <cstdio>
#include <string>

#include "json_hashes.hpp"

struct PlanTag {
  static constexpr std::string_view kType = "control/JointCommandSequence";
  static constexpr std::uint64_t kHash = kPlanHash;
  static constexpr std::size_t kCapacity = 1 << 20;
};
struct StatusTag {
  static constexpr std::string_view kType = "python:native_json_parts.Status";
  static constexpr std::uint64_t kHash = kStatusHash;
};

struct Echo : lk::Component {
  lk::In<lk::Json<PlanTag>> plan{this, "plan", {.queue = 4}};
  lk::Out<lk::Json<PlanTag>> echo{this, "echo"};
  lk::Out<lk::Json<StatusTag>> status{this, "status"};
  void activate() override { text_.reserve(256); }
  void forward() override {
    const lk::Json<PlanTag>* got = plan.take();
    if (got == nullptr) return;
    ++plans_;
    echo.write().text = got->text;  // copied into the port's own buffer when the step publishes it
    text_.clear();
    char line[160];
    std::snprintf(line, sizeof line, "{\"mode\":\"echoed\",\"plans\":%d,\"length\":%zu}", plans_, got->text.size());
    text_ = line;  // WHY no allocation here: activate() reserved more than this line takes
    status.write().text = text_;
  }
  int plans_ = 0;
  std::string text_;
};

struct EchoParams {
  int unused = 0;
};
LK_PARAMS(EchoParams, unused)

lk::System json_echo(const EchoParams&) {
  lk::System s{"json_echo"};
  auto& echo = s.add<Echo>("echo");
  s.expose(echo.plan, echo.echo, echo.status);
  return s;
}
LK_EXPORT(json_echo)
