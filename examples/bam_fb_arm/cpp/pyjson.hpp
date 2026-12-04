// pyjson.hpp: JSON read and written the way Python's `json` module does, for the five-bar Controller node's C++ side.
//
// Standard library only, C++17. Reading builds a small tree (allocation: done where a message is converted, never on
// the RT thread). Writing appends to a caller's std::string (no allocation while it stays within its reserve) and
// spells every value exactly as `json.dumps(value, separators=(",", ":"))` does, which is what like_keras'
// `codec.to_json` writes:
//   - a float as `float.__repr__` (the shortest digits that read back to the same double; fixed notation when its
//     decimal exponent is in (-4, 16], else `d.ddde+XX`; `.0` added to an integral value), `NaN`, `Infinity`,
//     `-Infinity` for the non-finite ones;
//   - a string with `ensure_ascii`: `\"` `\\` `\n` `\r` `\t` `\b` `\f`, every other code point outside space..`~` as
//     `\u00XX` (lower-case hex), above the BMP as a surrogate pair.
// It also holds the few Python format specs the node's words use: `{:g}`, `{:.Nf}` / `{:+.Nf}` and `{!r}` of a str.
//
// WHY its own file and not a library (Zach's rule for the mini PC's C++: stdlib only, no new dependency), and WHY
// Python's spelling: the Python reference node sends these values as Python objects, and the node's C++ side must send
// the same text, byte for byte, or the language switch would change what a reader sees.
#pragma once

#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace pyjson {

// ---------------------------------------------------------------- the tree read from a text

struct Value {
  enum Kind { kNull, kBool, kInt, kFloat, kString, kArray, kObject };
  Kind kind = kNull;
  bool boolean = false;
  double number = 0.0;   // kFloat (and kInt, as a double)
  std::string text;      // kString: decoded UTF-8; kInt: its digits as written
  std::vector<Value> items;
  std::vector<std::pair<std::string, Value>> members;  // in the order written

  bool is_null() const { return kind == kNull; }
  // The member `key` of an object, or nullptr.
  const Value* find(std::string_view key) const {
    for (const auto& member : members)
      if (member.first == key) return &member.second;
    return nullptr;
  }
  // The member `key`; throws naming it when it is missing.
  const Value& at(std::string_view key) const {
    const Value* found = find(key);
    if (found == nullptr) throw std::runtime_error("JSON: no member \"" + std::string(key) + "\"");
    return *found;
  }
  double as_double() const {
    if (kind != kFloat && kind != kInt) throw std::runtime_error("JSON: not a number");
    return number;
  }
  int64_t as_int() const {
    if (kind != kInt) throw std::runtime_error("JSON: not an integer");
    int64_t out = 0;
    std::from_chars(text.data(), text.data() + text.size(), out);
    return out;
  }
  const std::string& as_string() const {
    if (kind != kString) throw std::runtime_error("JSON: not a string");
    return text;
  }
  bool operator==(const Value& other) const {
    if (kind != other.kind) return false;
    switch (kind) {
      case kNull: return true;
      case kBool: return boolean == other.boolean;
      case kInt: return text == other.text;
      case kFloat: return std::memcmp(&number, &other.number, sizeof number) == 0;
      case kString: return text == other.text;
      case kArray: return items == other.items;
      case kObject: return members == other.members;
    }
    return false;
  }
  bool operator!=(const Value& other) const { return !(*this == other); }
};

namespace detail {

inline void append_utf8(std::string& out, uint32_t code) {
  if (code < 0x80) {
    out += static_cast<char>(code);
  } else if (code < 0x800) {
    out += static_cast<char>(0xC0 | (code >> 6));
    out += static_cast<char>(0x80 | (code & 0x3F));
  } else if (code < 0x10000) {  // a lone surrogate too (Python's str may hold one): written as WTF-8, read back alike
    out += static_cast<char>(0xE0 | (code >> 12));
    out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
    out += static_cast<char>(0x80 | (code & 0x3F));
  } else {
    out += static_cast<char>(0xF0 | (code >> 18));
    out += static_cast<char>(0x80 | ((code >> 12) & 0x3F));
    out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
    out += static_cast<char>(0x80 | (code & 0x3F));
  }
}

class Reader {
 public:
  explicit Reader(std::string_view text) : s_(text) {}

  Value document() {
    Value value = parse();
    space();
    if (at_ != s_.size()) fail("text after the value");
    return value;
  }

 private:
  [[noreturn]] void fail(const char* what) const {
    throw std::runtime_error(std::string("JSON: ") + what + " at byte " + std::to_string(at_));
  }
  void space() {
    while (at_ < s_.size() && (s_[at_] == ' ' || s_[at_] == '\n' || s_[at_] == '\r' || s_[at_] == '\t')) ++at_;
  }
  bool word(std::string_view w) {
    if (s_.substr(at_, w.size()) == w) { at_ += w.size(); return true; }
    return false;
  }
  Value parse() {
    space();
    if (at_ >= s_.size()) fail("unexpected end");
    Value v;
    const char c = s_[at_];
    if (c == '{') {
      v.kind = Value::kObject;
      ++at_;
      space();
      if (at_ < s_.size() && s_[at_] == '}') { ++at_; return v; }
      while (true) {
        space();
        if (at_ >= s_.size() || s_[at_] != '"') fail("expected a key");
        std::string key = string();
        space();
        if (at_ >= s_.size() || s_[at_] != ':') fail("expected ':'");
        ++at_;
        v.members.emplace_back(std::move(key), parse());
        space();
        if (at_ < s_.size() && s_[at_] == ',') { ++at_; continue; }
        if (at_ < s_.size() && s_[at_] == '}') { ++at_; return v; }
        fail("expected ',' or '}'");
      }
    }
    if (c == '[') {
      v.kind = Value::kArray;
      ++at_;
      space();
      if (at_ < s_.size() && s_[at_] == ']') { ++at_; return v; }
      while (true) {
        v.items.push_back(parse());
        space();
        if (at_ < s_.size() && s_[at_] == ',') { ++at_; continue; }
        if (at_ < s_.size() && s_[at_] == ']') { ++at_; return v; }
        fail("expected ',' or ']'");
      }
    }
    if (c == '"') { v.kind = Value::kString; v.text = string(); return v; }
    if (word("null")) return v;
    if (word("true")) { v.kind = Value::kBool; v.boolean = true; return v; }
    if (word("false")) { v.kind = Value::kBool; return v; }
    // Python's json reads (and writes) these three
    if (word("NaN")) { v.kind = Value::kFloat; v.number = std::nan(""); return v; }
    if (word("Infinity")) { v.kind = Value::kFloat; v.number = HUGE_VAL; return v; }
    if (word("-Infinity")) { v.kind = Value::kFloat; v.number = -HUGE_VAL; return v; }
    return number();
  }
  Value number() {
    const size_t start = at_;
    bool is_float = false;
    if (at_ < s_.size() && s_[at_] == '-') ++at_;
    while (at_ < s_.size()) {
      const char c = s_[at_];
      if (c >= '0' && c <= '9') { ++at_; continue; }
      if (c == '.' || c == 'e' || c == 'E' || c == '+' || c == '-') { is_float = true; ++at_; continue; }
      break;
    }
    if (at_ == start) fail("unexpected character");
    Value v;
    v.kind = is_float ? Value::kFloat : Value::kInt;
    const char* first = s_.data() + start;
    const char* last = s_.data() + at_;
    // WHY from_chars: correctly rounded (as Python's float()), and independent of the C locale
    auto [end, error] = std::from_chars(first, last, v.number);
    if (error != std::errc() && error != std::errc::result_out_of_range) fail("bad number");
    if (end != last) fail("bad number");
    if (!is_float) v.text.assign(first, last);
    return v;
  }
  uint32_t hex4() {
    if (at_ + 4 > s_.size()) fail("short \\u escape");
    uint32_t code = 0;
    for (int k = 0; k < 4; ++k) {
      const char c = s_[at_++];
      code <<= 4;
      if (c >= '0' && c <= '9') code |= static_cast<uint32_t>(c - '0');
      else if (c >= 'a' && c <= 'f') code |= static_cast<uint32_t>(c - 'a' + 10);
      else if (c >= 'A' && c <= 'F') code |= static_cast<uint32_t>(c - 'A' + 10);
      else fail("bad \\u escape");
    }
    return code;
  }
  std::string string() {
    ++at_;  // the opening quote
    std::string out;
    while (true) {
      if (at_ >= s_.size()) fail("unterminated string");
      const char c = s_[at_++];
      if (c == '"') return out;
      if (c != '\\') { out += c; continue; }
      if (at_ >= s_.size()) fail("unterminated escape");
      const char e = s_[at_++];
      switch (e) {
        case '"': out += '"'; break;
        case '\\': out += '\\'; break;
        case '/': out += '/'; break;
        case 'b': out += '\b'; break;
        case 'f': out += '\f'; break;
        case 'n': out += '\n'; break;
        case 'r': out += '\r'; break;
        case 't': out += '\t'; break;
        case 'u': {
          uint32_t code = hex4();
          if (code >= 0xD800 && code < 0xDC00 && s_.substr(at_, 2) == "\\u") {
            const size_t keep = at_;
            at_ += 2;
            const uint32_t low = hex4();
            if (low >= 0xDC00 && low < 0xE000) code = 0x10000 + ((code - 0xD800) << 10) + (low - 0xDC00);
            else at_ = keep;
          }
          append_utf8(out, code);
          break;
        }
        default: fail("bad escape");
      }
    }
  }

  std::string_view s_;
  size_t at_ = 0;
};

}  // namespace detail

inline Value parse(std::string_view text) { return detail::Reader(text).document(); }

// ---------------------------------------------------------------- writing, as Python's json does

// The shortest round-trip digits of a finite, non-zero |x| and its decimal point position: x = 0.DIGITS x 10^decpt.
// Returns the digit count.
inline int shortest_digits(double x, char* digits, int& decpt) {
  char buffer[64];
  auto result = std::to_chars(buffer, buffer + sizeof buffer, std::fabs(x), std::chars_format::scientific);
  const char* p = buffer;
  int n = 0;
  for (; p < result.ptr && *p != 'e'; ++p)
    if (*p != '.') digits[n++] = *p;
  int exponent = 0;
  if (p < result.ptr) {
    ++p;  // 'e'
    bool negative = *p == '-';
    if (*p == '+' || *p == '-') ++p;
    for (; p < result.ptr; ++p) exponent = exponent * 10 + (*p - '0');
    if (negative) exponent = -exponent;
  }
  while (n > 1 && digits[n - 1] == '0') --n;
  decpt = exponent + 1;
  return n;
}

// float.__repr__ (what json writes for a finite float).
inline void append_repr(std::string& out, double x) {
  if (std::isnan(x)) { out += "NaN"; return; }  // json's spelling; repr would say nan
  if (std::isinf(x)) { out += x > 0 ? "Infinity" : "-Infinity"; return; }
  if (std::signbit(x)) out += '-';
  if (x == 0.0) { out += "0.0"; return; }
  char digits[32];
  int decpt = 0;
  const int n = shortest_digits(x, digits, decpt);
  if (decpt > -4 && decpt <= 16) {  // CPython's format_float_short, mode 'r'
    if (decpt <= 0) {
      out += "0.";
      out.append(static_cast<size_t>(-decpt), '0');
      out.append(digits, static_cast<size_t>(n));
    } else if (decpt >= n) {
      out.append(digits, static_cast<size_t>(n));
      out.append(static_cast<size_t>(decpt - n), '0');
      out += ".0";
    } else {
      out.append(digits, static_cast<size_t>(decpt));
      out += '.';
      out.append(digits + decpt, static_cast<size_t>(n - decpt));
    }
    return;
  }
  out += digits[0];
  if (n > 1) {
    out += '.';
    out.append(digits + 1, static_cast<size_t>(n - 1));
  }
  const int exponent = decpt - 1;
  char tail[16];
  std::snprintf(tail, sizeof tail, "e%c%02d", exponent < 0 ? '-' : '+', exponent < 0 ? -exponent : exponent);
  out += tail;
}

inline void append_int(std::string& out, int64_t value) {
  char buffer[32];
  auto result = std::to_chars(buffer, buffer + sizeof buffer, value);
  out.append(buffer, result.ptr);
}

// The next code point of UTF-8 `s` at `i` (advanced); a malformed byte is taken as itself.
inline uint32_t next_code(std::string_view s, size_t& i) {
  const auto b = static_cast<unsigned char>(s[i]);
  int extra = b >= 0xF0 ? 3 : b >= 0xE0 ? 2 : b >= 0xC0 ? 1 : 0;
  if (extra > 0 && i + static_cast<size_t>(extra) >= s.size()) {
    ++i;
    return b;
  }
  uint32_t code = extra == 3 ? (b & 0x07u) : extra == 2 ? (b & 0x0Fu) : extra == 1 ? (b & 0x1Fu) : b;
  for (int k = 1; k <= extra; ++k) code = (code << 6) | (static_cast<unsigned char>(s[i + k]) & 0x3Fu);
  i += static_cast<size_t>(extra) + 1;
  return code;
}

// A str as json.dumps writes it (ensure_ascii=True), quotes included.
inline void append_str(std::string& out, std::string_view s) {
  static const char kHex[] = "0123456789abcdef";
  out += '"';
  size_t i = 0;
  while (i < s.size()) {
    const auto b = static_cast<unsigned char>(s[i]);
    if (b >= 0x20 && b < 0x7F && b != '"' && b != '\\') {
      out += static_cast<char>(b);
      ++i;
      continue;
    }
    if (b == '"') { out += "\\\""; ++i; continue; }
    if (b == '\\') { out += "\\\\"; ++i; continue; }
    if (b == '\n') { out += "\\n"; ++i; continue; }
    if (b == '\r') { out += "\\r"; ++i; continue; }
    if (b == '\t') { out += "\\t"; ++i; continue; }
    if (b == '\b') { out += "\\b"; ++i; continue; }
    if (b == '\f') { out += "\\f"; ++i; continue; }
    uint32_t code = next_code(s, i);
    auto unit = [&](uint32_t u) {
      out += "\\u";
      out += kHex[(u >> 12) & 0xF];
      out += kHex[(u >> 8) & 0xF];
      out += kHex[(u >> 4) & 0xF];
      out += kHex[u & 0xF];
    };
    if (code >= 0x10000) {
      code -= 0x10000;
      unit(0xD800 + (code >> 10));
      unit(0xDC00 + (code & 0x3FF));
    } else {
      unit(code);
    }
  }
  out += '"';
}

// Any tree, as json.dumps(separators=(",", ":")) writes the Python value it was read from.
inline void append_value(std::string& out, const Value& v) {
  switch (v.kind) {
    case Value::kNull: out += "null"; return;
    case Value::kBool: out += v.boolean ? "true" : "false"; return;
    case Value::kInt: out += v.text; return;
    case Value::kFloat: append_repr(out, v.number); return;
    case Value::kString: append_str(out, v.text); return;
    case Value::kArray: {
      out += '[';
      for (size_t k = 0; k < v.items.size(); ++k) {
        if (k) out += ',';
        append_value(out, v.items[k]);
      }
      out += ']';
      return;
    }
    case Value::kObject: {
      out += '{';
      for (size_t k = 0; k < v.members.size(); ++k) {
        if (k) out += ',';
        append_str(out, v.members[k].first);
        out += ':';
        append_value(out, v.members[k].second);
      }
      out += '}';
      return;
    }
  }
}

// ---------------------------------------------------------------- Python's format specs, for the node's words

// format(x, "g")
inline void append_g(std::string& out, double x) {
  if (std::isnan(x)) { out += "nan"; return; }
  if (std::isinf(x)) { out += x > 0 ? "inf" : "-inf"; return; }
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%g", x);
  out += buffer;
}

// format(x, ".{precision}f"), or "+.{precision}f" with `plus`
inline void append_fixed(std::string& out, double x, int precision, bool plus = false) {
  if (std::isnan(x)) { out += plus ? "+nan" : "nan"; return; }
  if (std::isinf(x)) { out += x > 0 ? (plus ? "+inf" : "inf") : "-inf"; return; }
  char buffer[400];
  std::snprintf(buffer, sizeof buffer, plus ? "%+.*f" : "%.*f", precision, x);
  out += buffer;
}

// Python's str.isprintable for one code point, as far as this node can tell without the Unicode tables: ASCII and
// Latin-1 exactly; above that, the separators, format and private-use code points a name could plausibly carry.
// KNOWN LIMIT (written down, not hidden): another non-printable code point above U+00FF is written raw where Python
// writes an escape.
inline bool printable(uint32_t c) {
  if (c < 0x20 || c == 0x7F) return false;
  if (c >= 0x80 && c <= 0xA0) return false;
  if (c == 0xAD) return false;
  if (c < 0x100) return true;
  if (c == 0x1680 || (c >= 0x2000 && c <= 0x200F) || (c >= 0x2028 && c <= 0x202F) || (c >= 0x205F && c <= 0x206F) ||
      c == 0x3000 || c == 0xFEFF || c == 0x180E || (c >= 0xD800 && c <= 0xDFFF) || (c >= 0xE000 && c <= 0xF8FF) ||
      (c >= 0xFFF9 && c <= 0xFFFB) || c >= 0xF0000)
    return false;
  return true;
}

// repr(s) of a Python str (what `{!r}` writes).
inline void append_repr_str(std::string& out, std::string_view s) {
  static const char kHex[] = "0123456789abcdef";
  const bool single = s.find('\'') != std::string_view::npos;
  const bool dbl = s.find('"') != std::string_view::npos;
  const char quote = single && !dbl ? '"' : '\'';
  out += quote;
  size_t i = 0;
  while (i < s.size()) {
    const size_t start = i;
    const uint32_t c = next_code(s, i);
    if (c == static_cast<uint32_t>(quote) || c == '\\') { out += '\\'; out += static_cast<char>(c); continue; }
    if (c == '\t') { out += "\\t"; continue; }
    if (c == '\n') { out += "\\n"; continue; }
    if (c == '\r') { out += "\\r"; continue; }
    if (printable(c)) { out.append(s.data() + start, i - start); continue; }
    if (c < 0x100) {
      out += "\\x";
      out += kHex[(c >> 4) & 0xF];
      out += kHex[c & 0xF];
    } else if (c < 0x10000) {
      out += "\\u";
      for (int shift = 12; shift >= 0; shift -= 4) out += kHex[(c >> shift) & 0xF];
    } else {
      out += "\\U";
      for (int shift = 28; shift >= 0; shift -= 4) out += kHex[(c >> shift) & 0xF];
    }
  }
  out += quote;
}

}  // namespace pyjson
