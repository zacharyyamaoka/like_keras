// json_probe: tests/test_bam_fb_native_json.py's way into pyjson.hpp and messages.hpp. Reads one JSON document per
// line on stdin and writes one line per document on stdout:
//   json_probe value     any JSON, read into the tree and written back (the float and string spelling)
//   json_probe sequence  a JointCommandSequence, read typed and written back from the typed fields
//   json_probe run       a SequenceRun, read typed (result, events, records, every ServoState) and written back
//   json_probe format    ["g" | ".2f" | "+.4f" | ... | "r", value]: the value in that Python format spec
// A line that cannot be read prints "ERROR <why>".
#include <iostream>
#include <string>

#include "messages.hpp"

namespace {

std::string run_line(const std::string& mode, const std::string& line) {
  std::string out;
  if (mode == "value") {
    pyjson::append_value(out, pyjson::parse(line));
  } else if (mode == "sequence") {
    bamfb::Sequence::parse(line).write(out);
  } else if (mode == "run") {
    const pyjson::Value v = pyjson::parse(line);
    const pyjson::Value& result = v.at("result");
    bamfb::Result typed;
    if (!result.is_null()) typed = bamfb::Result::read(result);
    std::string states;
    for (const pyjson::Value& state : v.at("states").items) {
      bamfb::StateRec record;
      bamfb::read_state(state, record);
      if (!states.empty()) states += ',';
      bamfb::write_state(states, record);
    }
    std::string steps, pace;
    pyjson::append_value(steps, v.at("steps"));
    pyjson::append_value(pace, v.at("pace"));
    bamfb::write_sequence_run(out, v.at("name").as_string(), v.at("status").as_string(),
                              result.is_null() ? nullptr : &typed, states, steps, pace);
  } else if (mode == "format") {
    const pyjson::Value v = pyjson::parse(line);
    const std::string& spec = v.items.at(0).as_string();
    const pyjson::Value& value = v.items.at(1);
    if (spec == "r") pyjson::append_repr_str(out, value.as_string());
    else if (spec == "g") pyjson::append_g(out, value.as_double());
    else if (spec[0] == '+') pyjson::append_fixed(out, value.as_double(), spec[2] - '0', true);
    else pyjson::append_fixed(out, value.as_double(), spec[1] - '0');
  } else {
    throw std::runtime_error("no mode " + mode);
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  std::ios::sync_with_stdio(false);
  const std::string mode = argc > 1 ? argv[1] : "value";
  std::string line;
  while (std::getline(std::cin, line)) {
    try {
      std::cout << run_line(mode, line) << '\n';
    } catch (const std::exception& error) {
      std::cout << "ERROR " << error.what() << '\n';
    }
  }
  return 0;
}
