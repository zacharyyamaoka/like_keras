// messages.hpp: the robot_msgs values the five-bar Controller node reads and writes as JSON text (like_keras CONTRACT
// §15 A69), typed: a JointCommandSequence (every step type: Command, Delay, Condition, JointCommandStep; every
// predicate; Record, FailWhen; a follow's JointTrajectory), and the SequenceRun it reports (the JointCommandResult with
// its events and records, every ServoState of the plan).
//
// Reading: from robot_msgs' `to_dict` as like_keras' `codec.to_json` writes it (field by field, `_type` tags). Writing:
// the same text, byte for byte (pyjson.hpp), in the field order `to_dict` / `dataclasses.fields` use. What the node
// does not run it still reads and writes whole (a Reduce, a ZeroCrossing, an Excitation, a trajectory's channels and
// limits are kept as read), so tests/test_bam_fb_native_json.py can hold every field to the Python text.
//
// Standard library only, C++17. Reading allocates (it runs where a message is converted, off the RT thread); the
// ServoState and SequenceRun writers append to a reserved std::string and allocate nothing while it has room.
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "pyjson.hpp"

namespace bamfb {

using pyjson::Value;

struct Opt {  // a float field that may be None
  bool has = false;
  double v = 0.0;
};

// ---------------------------------------------------------------- reading helpers

inline const Value& member(const Value& object, std::string_view key) { return object.at(key); }

inline Opt opt_number(const Value& object, std::string_view key) {
  const Value& v = object.at(key);
  if (v.is_null()) return {};
  return {true, v.as_double()};
}

inline std::vector<std::string> strings(const Value& array) {
  if (array.kind != Value::kArray) throw std::runtime_error("JSON: expected a list of str");
  std::vector<std::string> out;
  for (const Value& item : array.items) out.push_back(item.as_string());
  return out;
}

// A numpy array as robot_msgs' to_dict writes it: {"dtype": "<f8", "shape": [...], "data": [flat]}.
inline std::vector<double> f8_array(const Value& v, std::vector<int64_t>* shape = nullptr) {
  if (v.at("dtype").as_string() != "<f8") throw std::runtime_error("JSON: expected a float64 array");
  if (shape != nullptr) {
    shape->clear();
    for (const Value& d : v.at("shape").items) shape->push_back(d.as_int());
  }
  std::vector<double> out;
  for (const Value& item : v.at("data").items) out.push_back(item.as_double());
  return out;
}

inline void check_type(const Value& v, std::string_view type) {
  if (v.at("_type").as_string() != type)
    throw std::runtime_error("JSON: expected " + std::string(type) + ", got " + v.at("_type").as_string());
}

// ---------------------------------------------------------------- writing helpers

inline void key(std::string& out, const char* name, bool first = false) {
  if (!first) out += ',';
  out += '"';
  out += name;
  out += "\":";
}
inline void opt(std::string& out, const Opt& value) {
  if (value.has) pyjson::append_repr(out, value.v);
  else out += "null";
}
inline void str_list(std::string& out, const std::vector<std::string>& items) {
  out += '[';
  for (size_t k = 0; k < items.size(); ++k) {
    if (k) out += ',';
    pyjson::append_str(out, items[k]);
  }
  out += ']';
}
inline void f8(std::string& out, const double* data, size_t count, const int64_t* shape, size_t dims) {
  out += "{\"dtype\":\"<f8\",\"shape\":[";
  for (size_t k = 0; k < dims; ++k) {
    if (k) out += ',';
    pyjson::append_int(out, shape[k]);
  }
  out += "],\"data\":[";
  for (size_t k = 0; k < count; ++k) {
    if (k) out += ',';
    pyjson::append_repr(out, data[k]);
  }
  out += "]}";
}
inline void i8(std::string& out, const int64_t* data, size_t count) {
  out += "{\"dtype\":\"<i8\",\"shape\":[";
  pyjson::append_int(out, static_cast<int64_t>(count));
  out += "],\"data\":[";
  for (size_t k = 0; k < count; ++k) {
    if (k) out += ',';
    pyjson::append_int(out, data[k]);
  }
  out += "]}";
}

// ---------------------------------------------------------------- a JointTrajectory (a follow's)

struct Trajectory {
  std::vector<double> t;
  std::vector<std::string> names;
  std::vector<double> positions;  // row-major (samples, joints)
  bool has_velocities = false, has_accelerations = false, has_effort = false;
  std::vector<double> velocities, accelerations, effort;
  double stamp = 0.0;
  std::string frame_id;
  std::vector<std::pair<std::string, std::string>> meta;
  Value channels, limits;  // kept as read: the JTC law reads neither
  Value source;            // the whole JSON object: what two follows compare to share one trajectory

  size_t samples() const { return t.size(); }
  size_t joints() const { return names.size(); }
  double duration() const { return t.empty() ? 0.0 : t.back() - t.front(); }

  static Trajectory read(const Value& v) {
    check_type(v, "trajectory/JointTrajectory");
    Trajectory out;
    out.source = v;
    out.t = f8_array(v.at("t"));
    out.channels = v.at("channels");
    const Value& header = v.at("header");
    out.stamp = header.at("stamp").as_double();
    out.frame_id = header.at("frame_id").as_string();
    for (const auto& m : header.at("meta").members) out.meta.emplace_back(m.first, m.second.as_string());
    out.names = strings(v.at("joint_names"));
    out.positions = f8_array(v.at("positions"));
    auto optional = [&](const char* name, bool& has, std::vector<double>& into) {
      const Value& a = v.at(name);
      has = !a.is_null();
      if (has) into = f8_array(a);
    };
    optional("velocities", out.has_velocities, out.velocities);
    optional("accelerations", out.has_accelerations, out.accelerations);
    optional("effort", out.has_effort, out.effort);
    out.limits = v.at("limits");
    if (out.positions.size() != out.t.size() * out.names.size())
      throw std::runtime_error("JSON: a JointTrajectory's positions are not (len(t), len(joint_names))");
    return out;
  }

  // The same trajectory on `joints` only, in that order (JointTrajectory.select).
  Trajectory select(const std::vector<std::string>& joints) const {
    Trajectory out = *this;
    out.names = joints;
    std::vector<size_t> column;
    for (const auto& j : joints)
      for (size_t k = 0; k < names.size(); ++k)
        if (names[k] == j) column.push_back(k);
    auto pick = [&](const std::vector<double>& from, std::vector<double>& into) {
      into.clear();
      for (size_t r = 0; r < samples(); ++r)
        for (size_t c : column) into.push_back(from[r * names.size() + c]);
    };
    pick(positions, out.positions);
    if (has_velocities) pick(velocities, out.velocities);
    if (has_accelerations) pick(accelerations, out.accelerations);
    if (has_effort) pick(effort, out.effort);
    return out;
  }

  void write(std::string& out) const {
    out += "{\"_type\":\"trajectory/JointTrajectory\"";
    const int64_t n = static_cast<int64_t>(samples()), j = static_cast<int64_t>(joints());
    const int64_t one[1] = {n}, two[2] = {n, j};
    key(out, "t");
    f8(out, t.data(), t.size(), one, 1);
    key(out, "channels");
    pyjson::append_value(out, channels);
    key(out, "header");
    out += "{\"_type\":\"std/Header\",\"stamp\":";
    pyjson::append_repr(out, stamp);
    key(out, "frame_id");
    pyjson::append_str(out, frame_id);
    key(out, "meta");
    out += '{';
    for (size_t k = 0; k < meta.size(); ++k) {
      if (k) out += ',';
      pyjson::append_str(out, meta[k].first);
      out += ':';
      pyjson::append_str(out, meta[k].second);
    }
    out += "}}";
    key(out, "joint_names");
    str_list(out, names);
    key(out, "positions");
    f8(out, positions.data(), positions.size(), two, 2);
    auto optional = [&](const char* name, bool has, const std::vector<double>& values) {
      key(out, name);
      if (has) f8(out, values.data(), values.size(), two, 2);
      else out += "null";
    };
    optional("velocities", has_velocities, velocities);
    optional("accelerations", has_accelerations, accelerations);
    optional("effort", has_effort, effort);
    key(out, "limits");
    pyjson::append_value(out, limits);
    out += '}';
  }
};

// ---------------------------------------------------------------- JointCommand

struct JointCmd {
  std::string joint, mode;
  Opt position, distance, speed, max_effort;
  double feedforward = 0.0;
  Opt velocity;
  int trajectory = -1;  // an index into Sequence::trajectories (-1: None)
  bool has_via = false;
  std::string via;
  Opt stiffness, damping, rate, limit;
  Value excitation;  // kept as read (the node declines an excite)
  bool has_levels = false;
  double levels[2] = {0.0, 0.0};
  Opt hysteresis, d_axis_current;
};

// ---------------------------------------------------------------- the predicates, Record, FailWhen

// One predicate. The numbers sit where the C++ law's Pred row reads them (a, b, c; n), as robot_msgs'
// joint_command_controller_cpp.py fills that row.
struct Pred {
  std::string type;  // the _type after "control/": "Elapsed", "Reached", ...
  std::string joint;
  std::vector<std::string> joints;
  double a = 0.0, b = 0.0, c = 0.0;
  Opt effort;        // InCollision.effort
  std::string word;  // Settled.measure, Drift.since, Above/Below.channel
  int64_t n = 0;     // Ringing.cycles, RelaySwitches.n

  static Pred read(const Value& v) {
    Pred p;
    const std::string& tag = v.at("_type").as_string();
    if (tag.rfind("control/", 0) != 0) throw std::runtime_error("JSON: not a predicate: " + tag);
    p.type = tag.substr(8);
    const std::string& t = p.type;
    if (t == "Elapsed") {
      p.a = v.at("duration").as_double();
    } else if (t == "Reached") {
      p.joints = strings(v.at("joints"));
      p.a = v.at("tolerance").as_double(), p.b = v.at("speed").as_double(), p.c = v.at("dwell").as_double();
    } else if (t == "Settled") {
      p.joints = strings(v.at("joints"));
      p.b = v.at("speed").as_double(), p.c = v.at("dwell").as_double(), p.word = v.at("measure").as_string();
    } else if (t == "Stall") {
      p.joint = v.at("joint").as_string();
      p.a = v.at("lead").as_double(), p.b = v.at("speed").as_double(), p.c = v.at("dwell").as_double();
    } else if (t == "EffortStall") {
      p.joint = v.at("joint").as_string();
      p.a = v.at("effort").as_double(), p.b = v.at("speed").as_double(), p.c = v.at("dwell").as_double();
    } else if (t == "InCollision") {
      p.joint = v.at("joint").as_string();
      p.effort = opt_number(v, "effort");
    } else if (t == "TravelEnd") {
      p.joint = v.at("joint").as_string();
    } else if (t == "FollowEnded") {
      p.a = v.at("tolerance").as_double();
    } else if (t == "Drift") {
      p.joint = v.at("joint").as_string();
      p.a = v.at("max").as_double(), p.word = v.at("since").as_string();
    } else if (t == "Ringing") {
      p.joint = v.at("joint").as_string();
      p.a = v.at("amplitude").as_double(), p.n = v.at("cycles").as_int(), p.c = v.at("window").as_double();
    } else if (t == "TrackingError") {
      p.joints = strings(v.at("joints"));
      p.a = v.at("max").as_double(), p.c = v.at("dwell").as_double();
    } else if (t == "Above" || t == "Below") {
      p.joint = v.at("joint").as_string();
      p.word = v.at("channel").as_string(), p.a = v.at("limit").as_double();
    } else if (t == "RelaySwitches") {
      p.joint = v.at("joint").as_string();
      p.n = v.at("n").as_int();
    } else {
      throw std::runtime_error("JSON: not a predicate: " + tag);
    }
    return p;
  }

  // The joints it reads (robot_msgs' `watched()`).
  std::vector<std::string> watched() const {
    if (type == "Reached" || type == "Settled" || type == "TrackingError") return joints;
    if (type == "Elapsed" || type == "FollowEnded") return {};
    return {joint};
  }

  void write(std::string& out) const {
    out += "{\"_type\":\"control/";
    out += type;
    out += '"';
    auto num = [&](const char* name, double x) { key(out, name); pyjson::append_repr(out, x); };
    auto integer = [&](const char* name, int64_t x) { key(out, name); pyjson::append_int(out, x); };
    auto text = [&](const char* name, const std::string& s) { key(out, name); pyjson::append_str(out, s); };
    auto list = [&](const char* name) { key(out, name); str_list(out, joints); };
    const std::string& t = type;
    if (t == "Elapsed") num("duration", a);
    else if (t == "Reached") list("joints"), num("tolerance", a), num("speed", b), num("dwell", c);
    else if (t == "Settled") list("joints"), num("speed", b), num("dwell", c), text("measure", word);
    else if (t == "Stall") text("joint", joint), num("lead", a), num("speed", b), num("dwell", c);
    else if (t == "EffortStall") text("joint", joint), num("effort", a), num("speed", b), num("dwell", c);
    else if (t == "InCollision") text("joint", joint), key(out, "effort"), opt(out, effort);
    else if (t == "TravelEnd") text("joint", joint);
    else if (t == "FollowEnded") num("tolerance", a);
    else if (t == "Drift") text("joint", joint), num("max", a), text("since", word);
    else if (t == "Ringing") text("joint", joint), num("amplitude", a), integer("cycles", n), num("window", c);
    else if (t == "TrackingError") list("joints"), num("max", a), num("dwell", c);
    else if (t == "Above" || t == "Below") text("joint", joint), text("channel", word), num("limit", a);
    else if (t == "RelaySwitches") text("joint", joint), integer("n", n);
    out += '}';
  }
};

struct Rec {
  std::string joint, tag, channel;
  static Rec read(const Value& v) {
    check_type(v, "control/Record");
    return {v.at("joint").as_string(), v.at("tag").as_string(), v.at("channel").as_string()};
  }
  void write(std::string& out) const {
    out += "{\"_type\":\"control/Record\",\"joint\":";
    pyjson::append_str(out, joint);
    key(out, "tag");
    pyjson::append_str(out, tag);
    key(out, "channel");
    pyjson::append_str(out, channel);
    out += '}';
  }
};

struct Fail {
  Pred predicate;
  std::string reason;
};

// ---------------------------------------------------------------- the steps and the sequence

struct Step {
  enum Kind { kCommand, kDelay, kCondition, kJointCommandStep };
  Kind kind = kCommand;
  std::string name, call, label;
  // Command (and JointCommandStep's commands)
  std::vector<JointCmd> commands;
  Value reduce;  // a Reduce or ZeroCrossing, kept as read (the node declines one)
  // Delay
  double seconds = 0.0;
  // Condition (and JointCommandStep's done_when as `until`)
  std::vector<Pred> until;
  std::string mode = "all";
  std::vector<Fail> fail;
  Opt timeout;
  int record_kind = 0;  // 0: None, 1: one Record, 2: a list of them
  std::vector<Rec> records;
  bool has_sample = false;
  Rec sample;
  // JointCommandStep
  std::vector<std::pair<std::string, double>> define_position;
};

struct Sequence {
  std::vector<std::string> joint_names;
  std::vector<Step> steps;
  std::string name;
  Opt max_speed;
  std::string guard_policy = "log";
  std::vector<Trajectory> trajectories;  // each distinct follow trajectory once (one Python object, shared)

  static Sequence read(const Value& v) {
    check_type(v, "control/JointCommandSequence");
    Sequence s;
    s.joint_names = strings(v.at("joint_names"));
    for (const Value& step : v.at("steps").items) s.steps.push_back(s.read_step(step));
    s.name = v.at("name").as_string();
    s.max_speed = opt_number(v, "max_speed");
    s.guard_policy = v.at("guard_policy").as_string();
    return s;
  }

  static Sequence parse(std::string_view text) { return read(pyjson::parse(text)); }

  JointCmd read_command(const Value& v) {
    check_type(v, "control/JointCommand");
    JointCmd c;
    c.joint = v.at("joint").as_string();
    c.mode = v.at("mode").as_string();
    c.position = opt_number(v, "position");
    c.distance = opt_number(v, "distance");
    c.speed = opt_number(v, "speed");
    c.max_effort = opt_number(v, "max_effort");
    c.feedforward = v.at("feedforward_effort").as_double();
    c.velocity = opt_number(v, "velocity");
    const Value& trajectory = v.at("trajectory");
    if (!trajectory.is_null()) {
      // WHY by content: the Python reference groups a Command's follows by trajectory OBJECT; a sequence that crossed
      // as JSON carries one copy per joint, and the copies of one object are equal
      for (size_t k = 0; k < trajectories.size() && c.trajectory < 0; ++k)
        if (trajectories[k].source == trajectory) c.trajectory = static_cast<int>(k);
      if (c.trajectory < 0) {
        trajectories.push_back(Trajectory::read(trajectory));
        c.trajectory = static_cast<int>(trajectories.size() - 1);
      }
    }
    const Value& via = v.at("via");
    c.has_via = !via.is_null();
    if (c.has_via) c.via = via.as_string();
    c.stiffness = opt_number(v, "stiffness");
    c.damping = opt_number(v, "damping");
    c.rate = opt_number(v, "rate");
    c.limit = opt_number(v, "limit");
    c.excitation = v.at("excitation");
    const Value& levels = v.at("levels");
    c.has_levels = !levels.is_null();
    if (c.has_levels) c.levels[0] = levels.items.at(0).as_double(), c.levels[1] = levels.items.at(1).as_double();
    c.hysteresis = opt_number(v, "hysteresis");
    c.d_axis_current = opt_number(v, "d_axis_current");
    return c;
  }

  Step read_step(const Value& v) {
    Step s;
    const std::string& tag = v.at("_type").as_string();
    if (tag == "control/Command") {
      s.kind = Step::kCommand;
      for (const Value& c : v.at("commands").items) s.commands.push_back(read_command(c));
      s.reduce = v.at("reduce");
      s.name = v.at("name").as_string(), s.call = v.at("call").as_string(), s.label = v.at("label").as_string();
    } else if (tag == "control/Delay") {
      s.kind = Step::kDelay;
      s.seconds = v.at("seconds").as_double();
      s.name = v.at("name").as_string(), s.call = v.at("call").as_string(), s.label = v.at("label").as_string();
    } else if (tag == "control/Condition") {
      s.kind = Step::kCondition;
      for (const Value& p : v.at("until").items) s.until.push_back(Pred::read(p));
      s.mode = v.at("mode").as_string();
      for (const Value& f : v.at("fail").items) {
        check_type(f, "control/FailWhen");
        s.fail.push_back({Pred::read(f.at("predicate")), f.at("reason").as_string()});
      }
      s.timeout = opt_number(v, "timeout");
      const Value& record = v.at("record");
      if (record.kind == Value::kArray) {
        s.record_kind = 2;
        for (const Value& r : record.items) s.records.push_back(Rec::read(r));
      } else if (!record.is_null()) {
        s.record_kind = 1;
        s.records.push_back(Rec::read(record));
      }
      s.name = v.at("name").as_string(), s.call = v.at("call").as_string(), s.label = v.at("label").as_string();
      const Value& sample = v.at("sample");
      s.has_sample = !sample.is_null();
      if (s.has_sample) s.sample = Rec::read(sample);
    } else if (tag == "control/JointCommandStep") {
      s.kind = Step::kJointCommandStep;
      s.name = v.at("name").as_string();
      for (const Value& c : v.at("commands").items) s.commands.push_back(read_command(c));
      for (const Value& p : v.at("done_when").items) s.until.push_back(Pred::read(p));
      s.timeout = {true, v.at("timeout").as_double()};
      for (const auto& m : v.at("define_position").members) s.define_position.emplace_back(m.first, m.second.as_double());
    } else {
      throw std::runtime_error("JSON: " + tag + " is not a JointCommandStep, Command, Delay or Condition");
    }
    return s;
  }

  // ---- writing (the test's proof that every field was read)

  void write_command(std::string& out, const JointCmd& c) const {
    out += "{\"_type\":\"control/JointCommand\",\"joint\":";
    pyjson::append_str(out, c.joint);
    key(out, "mode");
    pyjson::append_str(out, c.mode);
    key(out, "position"), opt(out, c.position);
    key(out, "distance"), opt(out, c.distance);
    key(out, "speed"), opt(out, c.speed);
    key(out, "max_effort"), opt(out, c.max_effort);
    key(out, "feedforward_effort"), pyjson::append_repr(out, c.feedforward);
    key(out, "velocity"), opt(out, c.velocity);
    key(out, "trajectory");
    if (c.trajectory < 0) out += "null";
    else trajectories[static_cast<size_t>(c.trajectory)].write(out);
    key(out, "via");
    if (c.has_via) pyjson::append_str(out, c.via);
    else out += "null";
    key(out, "stiffness"), opt(out, c.stiffness);
    key(out, "damping"), opt(out, c.damping);
    key(out, "rate"), opt(out, c.rate);
    key(out, "limit"), opt(out, c.limit);
    key(out, "excitation"), pyjson::append_value(out, c.excitation);
    key(out, "levels");
    if (c.has_levels) {
      out += '[';
      pyjson::append_repr(out, c.levels[0]);
      out += ',';
      pyjson::append_repr(out, c.levels[1]);
      out += ']';
    } else {
      out += "null";
    }
    key(out, "hysteresis"), opt(out, c.hysteresis);
    key(out, "d_axis_current"), opt(out, c.d_axis_current);
    out += '}';
  }

  void write_commands(std::string& out, const std::vector<JointCmd>& commands) const {
    out += '[';
    for (size_t k = 0; k < commands.size(); ++k) {
      if (k) out += ',';
      write_command(out, commands[k]);
    }
    out += ']';
  }

  static void write_preds(std::string& out, const std::vector<Pred>& preds) {
    out += '[';
    for (size_t k = 0; k < preds.size(); ++k) {
      if (k) out += ',';
      preds[k].write(out);
    }
    out += ']';
  }

  void write_step(std::string& out, const Step& s) const {
    auto meta = [&]() {
      key(out, "name"), pyjson::append_str(out, s.name);
      key(out, "call"), pyjson::append_str(out, s.call);
      key(out, "label"), pyjson::append_str(out, s.label);
    };
    switch (s.kind) {
      case Step::kCommand:
        out += "{\"_type\":\"control/Command\",\"commands\":";
        write_commands(out, s.commands);
        key(out, "reduce"), pyjson::append_value(out, s.reduce);
        meta();
        break;
      case Step::kDelay:
        out += "{\"_type\":\"control/Delay\",\"seconds\":";
        pyjson::append_repr(out, s.seconds);
        meta();
        break;
      case Step::kCondition:
        out += "{\"_type\":\"control/Condition\",\"until\":";
        write_preds(out, s.until);
        key(out, "mode"), pyjson::append_str(out, s.mode);
        key(out, "fail");
        out += '[';
        for (size_t k = 0; k < s.fail.size(); ++k) {
          if (k) out += ',';
          out += "{\"_type\":\"control/FailWhen\",\"predicate\":";
          s.fail[k].predicate.write(out);
          key(out, "reason"), pyjson::append_str(out, s.fail[k].reason);
          out += '}';
        }
        out += ']';
        key(out, "timeout"), opt(out, s.timeout);
        key(out, "record");
        if (s.record_kind == 0) {
          out += "null";
        } else if (s.record_kind == 1) {
          s.records[0].write(out);
        } else {
          out += '[';
          for (size_t k = 0; k < s.records.size(); ++k) {
            if (k) out += ',';
            s.records[k].write(out);
          }
          out += ']';
        }
        meta();
        key(out, "sample");
        if (s.has_sample) s.sample.write(out);
        else out += "null";
        break;
      case Step::kJointCommandStep:
        out += "{\"_type\":\"control/JointCommandStep\",\"name\":";
        pyjson::append_str(out, s.name);
        key(out, "commands"), write_commands(out, s.commands);
        key(out, "done_when"), write_preds(out, s.until);
        key(out, "timeout"), pyjson::append_repr(out, s.timeout.v);
        key(out, "define_position");
        out += '{';
        for (size_t k = 0; k < s.define_position.size(); ++k) {
          if (k) out += ',';
          pyjson::append_str(out, s.define_position[k].first);
          out += ':';
          pyjson::append_repr(out, s.define_position[k].second);
        }
        out += '}';
        break;
    }
    out += '}';
  }

  void write(std::string& out) const {
    out += "{\"_type\":\"control/JointCommandSequence\",\"joint_names\":";
    str_list(out, joint_names);
    key(out, "steps");
    out += '[';
    for (size_t k = 0; k < steps.size(); ++k) {
      if (k) out += ',';
      write_step(out, steps[k]);
    }
    out += ']';
    key(out, "name"), pyjson::append_str(out, name);
    key(out, "max_speed"), opt(out, max_speed);
    key(out, "guard_policy"), pyjson::append_str(out, guard_policy);
    out += '}';
  }
};

// ---------------------------------------------------------------- a ServoState (what the run reports, per tick)

constexpr int kMaxState = 16;  // like_keras' lk::kMaxJoints: the ServoState view's capacity
constexpr int kMaxMeta = 32;   // its maps' (rm::kMaxMeta)

struct HeaderRec {
  double stamp = 0.0;
  std::string_view frame_id;
  int nmeta = 0;
  std::string_view meta_key[kMaxMeta], meta_text[kMaxMeta];  // Header.meta: str -> str
};

struct TruthRec {
  int n = 0;
  std::string_view name[kMaxState];
  double position[kMaxState] = {};
  bool has_velocity = false, has_effort = false, has_stop_effort = false;
  double velocity[kMaxState] = {}, effort[kMaxState] = {}, stop_effort[kMaxState] = {};
  std::string_view source;
  int nmeta = 0;
  std::string_view meta_key[kMaxMeta];
  double meta_value[kMaxMeta] = {};  // GroundTruth.meta: str -> float
  HeaderRec header;
};

// One ServoState by view: the strings point into storage the caller keeps alive while it is written.
struct StateRec {
  int n = 0;
  std::string_view name[kMaxState];
  double position[kMaxState] = {};
  bool has_velocity = false, has_effort = false, has_temperature = false, has_voltage = false, has_fault = false;
  double velocity[kMaxState] = {}, effort[kMaxState] = {}, temperature[kMaxState] = {}, voltage[kMaxState] = {};
  int64_t fault[kMaxState] = {};
  int64_t seq = 0;
  HeaderRec header;
  bool has_truth = false;
  TruthRec truth;
};

inline void write_header(std::string& out, const HeaderRec& h) {
  out += "{\"_type\":\"std/Header\",\"stamp\":";
  pyjson::append_repr(out, h.stamp);
  key(out, "frame_id"), pyjson::append_str(out, h.frame_id);
  key(out, "meta");
  out += '{';
  for (int k = 0; k < h.nmeta; ++k) {
    if (k) out += ',';
    pyjson::append_str(out, h.meta_key[k]);
    out += ':';
    pyjson::append_str(out, h.meta_text[k]);
  }
  out += "}}";
}

inline void write_names(std::string& out, const std::string_view* names, int n) {
  out += '[';
  for (int k = 0; k < n; ++k) {
    if (k) out += ',';
    pyjson::append_str(out, names[k]);
  }
  out += ']';
}

// robot_msgs ServoState.to_dict, as json writes it.
inline void write_state(std::string& out, const StateRec& s) {
  const int64_t shape[1] = {s.n};
  const size_t n = static_cast<size_t>(s.n);
  auto channel = [&](const char* name, bool has, const double* values) {
    key(out, name);
    if (has) f8(out, values, n, shape, 1);
    else out += "null";
  };
  out += "{\"_type\":\"control/ServoState\",\"name\":";
  write_names(out, s.name, s.n);
  key(out, "position"), f8(out, s.position, n, shape, 1);
  channel("velocity", s.has_velocity, s.velocity);
  channel("effort", s.has_effort, s.effort);
  channel("temperature", s.has_temperature, s.temperature);
  channel("voltage", s.has_voltage, s.voltage);
  key(out, "fault");
  if (s.has_fault) i8(out, s.fault, n);
  else out += "null";
  key(out, "seq"), pyjson::append_int(out, s.seq);
  key(out, "header"), write_header(out, s.header);
  key(out, "truth");
  if (!s.has_truth) {
    out += "null}";
    return;
  }
  const TruthRec& t = s.truth;
  const int64_t tshape[1] = {t.n};
  const size_t tn = static_cast<size_t>(t.n);
  out += "{\"_type\":\"control/GroundTruth\",\"name\":";
  write_names(out, t.name, t.n);
  key(out, "position"), f8(out, t.position, tn, tshape, 1);
  auto truth_channel = [&](const char* name, bool has, const double* values) {
    key(out, name);
    if (has) f8(out, values, tn, tshape, 1);
    else out += "null";
  };
  truth_channel("velocity", t.has_velocity, t.velocity);
  truth_channel("effort", t.has_effort, t.effort);
  truth_channel("stop_effort", t.has_stop_effort, t.stop_effort);
  key(out, "source"), pyjson::append_str(out, t.source);
  key(out, "meta");
  out += '{';
  for (int k = 0; k < t.nmeta; ++k) {
    if (k) out += ',';
    pyjson::append_str(out, t.meta_key[k]);
    out += ':';
    pyjson::append_repr(out, t.meta_value[k]);
  }
  out += '}';
  key(out, "header"), write_header(out, t.header);
  out += "}}";
}

// A ServoState read from its JSON (the test's way in; the node fills a StateRec from the port's view). The strings
// point into `v`, which must outlive the record.
inline void read_header(const Value& v, HeaderRec& h) {
  check_type(v, "std/Header");
  h.stamp = v.at("stamp").as_double();
  h.frame_id = v.at("frame_id").as_string();
  h.nmeta = 0;
  for (const auto& m : v.at("meta").members) {
    if (h.nmeta == kMaxMeta) throw std::runtime_error("JSON: a Header.meta over 32 entries");
    h.meta_key[h.nmeta] = m.first, h.meta_text[h.nmeta++] = m.second.as_string();
  }
}

inline int read_f8_into(const Value& v, double* into) {
  const Value& data = v.at("data");
  if (v.at("dtype").as_string() != "<f8") throw std::runtime_error("JSON: expected a float64 array");
  if (data.items.size() > static_cast<size_t>(kMaxState)) throw std::runtime_error("JSON: over 16 joints");
  for (size_t k = 0; k < data.items.size(); ++k) into[k] = data.items[k].as_double();
  return static_cast<int>(data.items.size());
}

inline void read_state(const Value& v, StateRec& s) {
  check_type(v, "control/ServoState");
  const Value& names = v.at("name");
  if (names.items.size() > static_cast<size_t>(kMaxState)) throw std::runtime_error("JSON: over 16 joints");
  s.n = static_cast<int>(names.items.size());
  for (int k = 0; k < s.n; ++k) s.name[k] = names.items[static_cast<size_t>(k)].as_string();
  read_f8_into(v.at("position"), s.position);
  auto channel = [&](const char* name, bool& has, double* into) {
    const Value& a = v.at(name);
    has = !a.is_null();
    if (has) read_f8_into(a, into);
  };
  channel("velocity", s.has_velocity, s.velocity);
  channel("effort", s.has_effort, s.effort);
  channel("temperature", s.has_temperature, s.temperature);
  channel("voltage", s.has_voltage, s.voltage);
  const Value& fault = v.at("fault");
  s.has_fault = !fault.is_null();
  if (s.has_fault) {
    if (fault.at("dtype").as_string() != "<i8") throw std::runtime_error("JSON: expected an int64 array");
    const auto& items = fault.at("data").items;
    for (size_t k = 0; k < items.size() && k < static_cast<size_t>(kMaxState); ++k) s.fault[k] = items[k].as_int();
  }
  s.seq = v.at("seq").as_int();
  read_header(v.at("header"), s.header);
  const Value& truth = v.at("truth");
  s.has_truth = !truth.is_null();
  if (!s.has_truth) return;
  check_type(truth, "control/GroundTruth");
  TruthRec& t = s.truth;
  const Value& tnames = truth.at("name");
  t.n = static_cast<int>(tnames.items.size());
  for (int k = 0; k < t.n && k < kMaxState; ++k) t.name[k] = tnames.items[static_cast<size_t>(k)].as_string();
  read_f8_into(truth.at("position"), t.position);
  auto truth_channel = [&](const char* name, bool& has, double* into) {
    const Value& a = truth.at(name);
    has = !a.is_null();
    if (has) read_f8_into(a, into);
  };
  truth_channel("velocity", t.has_velocity, t.velocity);
  truth_channel("effort", t.has_effort, t.effort);
  truth_channel("stop_effort", t.has_stop_effort, t.stop_effort);
  t.source = truth.at("source").as_string();
  t.nmeta = 0;
  for (const auto& m : truth.at("meta").members) {
    if (t.nmeta == kMaxMeta) throw std::runtime_error("JSON: a GroundTruth.meta over 32 entries");
    t.meta_key[t.nmeta] = m.first, t.meta_value[t.nmeta++] = m.second.as_double();
  }
  read_header(truth.at("header"), t.header);
}

// ---------------------------------------------------------------- the JointCommandResult and the SequenceRun

struct Event {  // robot_msgs.control.joint_command_controller.Event
  double t = 0.0;
  std::string kind;
  bool has_joint = false;
  std::string joint;
  std::string message;
};

struct Recorded {  // one RecordedValue: (state_stamp, joint, channel, value)
  double stamp = 0.0;
  std::string joint, channel;
  double value = 0.0;
};

// What the node's run keeps: `events` and `records` reused across runs (their strings keep their capacity), so a tick
// that adds one allocates nothing while the pools have room.
struct Result {
  std::string status, reason;
  std::vector<Event> events;
  size_t n_events = 0;
  Value hardstops, zeros;  // the node runs no reduction: {} (kept as read for the test)
  std::vector<std::pair<std::string, std::vector<Recorded>>> records;
  size_t n_tags = 0;
  std::vector<size_t> n_values;  // per tag

  void reset() {
    status.clear(), reason.clear();
    n_events = 0, n_tags = 0;
    hardstops = Value(), zeros = Value();
    hardstops.kind = zeros.kind = Value::kObject;
  }
  Event& add_event() {
    if (n_events == events.size()) events.emplace_back();
    return events[n_events++];
  }
  Recorded& add_record(std::string_view tag) {
    size_t k = 0;
    while (k < n_tags && records[k].first != tag) ++k;
    if (k == n_tags) {
      if (n_tags == records.size()) records.emplace_back(), n_values.push_back(0);
      records[k].first.assign(tag.data(), tag.size());
      n_values[k] = 0;
      ++n_tags;
    }
    auto& values = records[k].second;
    if (n_values[k] == values.size()) values.emplace_back();
    return values[n_values[k]++];
  }

  static Result read(const Value& v) {
    Result r;
    r.reset();
    r.status = v.at("status").as_string();
    r.reason = v.at("reason").as_string();
    for (const Value& e : v.at("events").items) {
      Event& event = r.add_event();
      event.t = e.at("t").as_double();
      event.kind = e.at("kind").as_string();
      const Value& joint = e.at("joint");
      event.has_joint = !joint.is_null();
      if (event.has_joint) event.joint = joint.as_string();
      event.message = e.at("message").as_string();
    }
    r.hardstops = v.at("hardstops");
    r.zeros = v.at("zeros");
    for (const auto& tag : v.at("records").members)
      for (const Value& row : tag.second.items) {
        Recorded& value = r.add_record(tag.first);
        value.stamp = row.items.at(0).as_double();
        value.joint = row.items.at(1).as_string();
        value.channel = row.items.at(2).as_string();
        value.value = row.items.at(3).as_double();
      }
    return r;
  }

  void write(std::string& out) const {
    out += "{\"status\":";
    pyjson::append_str(out, status);
    key(out, "reason"), pyjson::append_str(out, reason);
    key(out, "events");
    out += '[';
    for (size_t k = 0; k < n_events; ++k) {
      const Event& e = events[k];
      if (k) out += ',';
      out += "{\"t\":";
      pyjson::append_repr(out, e.t);
      key(out, "kind"), pyjson::append_str(out, e.kind);
      key(out, "joint");
      if (e.has_joint) pyjson::append_str(out, e.joint);
      else out += "null";
      key(out, "message"), pyjson::append_str(out, e.message);
      out += '}';
    }
    out += ']';
    key(out, "hardstops"), pyjson::append_value(out, hardstops);
    key(out, "zeros"), pyjson::append_value(out, zeros);
    key(out, "records");
    out += '{';
    for (size_t k = 0; k < n_tags; ++k) {
      if (k) out += ',';
      pyjson::append_str(out, records[k].first);
      out += ":[";
      for (size_t i = 0; i < n_values[k]; ++i) {
        const Recorded& value = records[k].second[i];
        if (i) out += ',';
        out += '[';
        pyjson::append_repr(out, value.stamp);
        out += ',';
        pyjson::append_str(out, value.joint);
        out += ',';
        pyjson::append_str(out, value.channel);
        out += ',';
        pyjson::append_repr(out, value.value);
        out += ']';
      }
      out += ']';
    }
    out += "}}";
  }
};

// robot_msgs SequenceRun (a plain dataclass, field by field): `states_text` is its states already written, comma
// separated (the node appends one per tick), `steps_text` and `pace_text` its steps and pace as JSON.
inline void write_sequence_run(std::string& out, std::string_view name, std::string_view status, const Result* result,
                               std::string_view states_text, std::string_view steps_text, std::string_view pace_text) {
  out += "{\"name\":";
  pyjson::append_str(out, name);
  key(out, "status"), pyjson::append_str(out, status);
  key(out, "result");
  if (result == nullptr) out += "null";
  else result->write(out);
  key(out, "states");
  out += '[';
  out += states_text;
  out += ']';
  key(out, "steps");
  out += steps_text;
  key(out, "pace");
  out += pace_text;
  out += '}';
}

}  // namespace bamfb
