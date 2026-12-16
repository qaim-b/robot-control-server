#include "rcs/bridge/json.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <system_error>
#include <utility>

#include "rcs/bridge/utf8.hpp"

namespace rcs::bridge::json {

const Value* Value::find(std::string_view key) const noexcept {
  if (type != Type::kObject) return nullptr;
  for (std::size_t i = 0; i < keys.size(); ++i) {
    if (keys[i] == key) return &items[i];
  }
  return nullptr;
}

namespace {

class Parser {
 public:
  Parser(std::string_view text, ParseLimits limits) : s_(text), limits_(limits) {}

  std::optional<Value> run() {
    Value v;
    skip_ws();
    if (!value(v, 0)) return std::nullopt;
    skip_ws();
    if (i_ != s_.size()) return error("trailing characters");
    return v;
  }

  const std::string& message() const noexcept { return message_; }

 private:
  std::nullopt_t error(const char* what) {
    if (message_.empty()) message_ = std::string(what) + " at offset " + std::to_string(i_);
    return std::nullopt;
  }
  bool fail(const char* what) {
    (void)error(what);
    return false;
  }

  void skip_ws() noexcept {
    while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t' || s_[i_] == '\n' || s_[i_] == '\r'))
      ++i_;
  }

  bool literal(std::string_view word) {
    if (s_.substr(i_, word.size()) != word) return fail("invalid literal");
    i_ += word.size();
    return true;
  }

  bool value(Value& out, std::size_t depth) {
    if (i_ >= s_.size()) return fail("unexpected end of input");
    switch (s_[i_]) {
      case '{':
        return object(out, depth + 1);
      case '[':
        return array(out, depth + 1);
      case '"':
        out.type = Value::Type::kString;
        return string(out.string);
      case 't':
        out.type = Value::Type::kBool;
        out.boolean = true;
        return literal("true");
      case 'f':
        out.type = Value::Type::kBool;
        out.boolean = false;
        return literal("false");
      case 'n':
        out.type = Value::Type::kNull;
        return literal("null");
      default:
        out.type = Value::Type::kNumber;
        return number(out.number);
    }
  }

  bool object(Value& out, std::size_t depth) {
    if (depth > limits_.max_depth) return fail("nesting too deep");
    out.type = Value::Type::kObject;
    ++i_;  // '{'
    skip_ws();
    if (i_ < s_.size() && s_[i_] == '}') {
      ++i_;
      return true;
    }
    for (;;) {
      skip_ws();
      if (i_ >= s_.size() || s_[i_] != '"') return fail("expected a member name");
      std::string key;
      if (!string(key)) return false;
      for (const auto& k : out.keys) {
        if (k == key) return fail("duplicate member name");
      }
      skip_ws();
      if (i_ >= s_.size() || s_[i_] != ':') return fail("expected ':'");
      ++i_;
      skip_ws();
      Value v;
      if (!value(v, depth)) return false;
      out.keys.push_back(std::move(key));
      out.items.push_back(std::move(v));
      skip_ws();
      if (i_ < s_.size() && s_[i_] == ',') {
        ++i_;
        continue;
      }
      if (i_ < s_.size() && s_[i_] == '}') {
        ++i_;
        return true;
      }
      return fail("expected ',' or '}'");
    }
  }

  bool array(Value& out, std::size_t depth) {
    if (depth > limits_.max_depth) return fail("nesting too deep");
    out.type = Value::Type::kArray;
    ++i_;  // '['
    skip_ws();
    if (i_ < s_.size() && s_[i_] == ']') {
      ++i_;
      return true;
    }
    for (;;) {
      skip_ws();
      Value v;
      if (!value(v, depth)) return false;
      out.items.push_back(std::move(v));
      skip_ws();
      if (i_ < s_.size() && s_[i_] == ',') {
        ++i_;
        continue;
      }
      if (i_ < s_.size() && s_[i_] == ']') {
        ++i_;
        return true;
      }
      return fail("expected ',' or ']'");
    }
  }

  static int hex(char c) noexcept {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  }

  bool hex4(std::uint32_t& out) {
    if (i_ + 4 > s_.size()) return fail("truncated \\u escape");
    out = 0;
    for (std::size_t k = 0; k < 4; ++k) {
      const int h = hex(s_[i_ + k]);
      if (h < 0) return fail("bad \\u escape");
      out = (out << 4) | static_cast<std::uint32_t>(h);
    }
    i_ += 4;
    return true;
  }

  static void append_utf8(std::string& out, std::uint32_t cp) {
    if (cp < 0x80) {
      out.push_back(static_cast<char>(cp));
    } else if (cp < 0x800) {
      out.push_back(static_cast<char>(0xC0U | (cp >> 6)));
      out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    } else if (cp < 0x10000) {
      out.push_back(static_cast<char>(0xE0U | (cp >> 12)));
      out.push_back(static_cast<char>(0x80U | ((cp >> 6) & 0x3FU)));
      out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    } else {
      out.push_back(static_cast<char>(0xF0U | (cp >> 18)));
      out.push_back(static_cast<char>(0x80U | ((cp >> 12) & 0x3FU)));
      out.push_back(static_cast<char>(0x80U | ((cp >> 6) & 0x3FU)));
      out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    }
  }

  bool string(std::string& out) {
    ++i_;  // opening quote
    for (;;) {
      if (i_ >= s_.size()) return fail("unterminated string");
      const char c = s_[i_];
      if (c == '"') {
        ++i_;
        return true;
      }
      if (static_cast<unsigned char>(c) < 0x20) return fail("control character in a string");
      if (c != '\\') {
        out.push_back(c);
        ++i_;
        continue;
      }
      if (++i_ >= s_.size()) return fail("unterminated escape");
      const char e = s_[i_++];
      switch (e) {
        case '"':
        case '\\':
        case '/':
          out.push_back(e);
          break;
        case 'b':
          out.push_back('\b');
          break;
        case 'f':
          out.push_back('\f');
          break;
        case 'n':
          out.push_back('\n');
          break;
        case 'r':
          out.push_back('\r');
          break;
        case 't':
          out.push_back('\t');
          break;
        case 'u': {
          std::uint32_t cp = 0;
          if (!hex4(cp)) return false;
          if (cp >= 0xDC00 && cp <= 0xDFFF) return fail("lone low surrogate");
          if (cp >= 0xD800 && cp <= 0xDBFF) {
            std::uint32_t lo = 0;
            if (s_.substr(i_, 2) != "\\u") return fail("lone high surrogate");
            i_ += 2;
            if (!hex4(lo)) return false;
            if (lo < 0xDC00 || lo > 0xDFFF) return fail("lone high surrogate");
            cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
          }
          append_utf8(out, cp);
          break;
        }
        default:
          return fail("unknown escape");
      }
    }
  }

  bool number(double& out) {
    const std::size_t start = i_;
    auto digit = [&](std::size_t k) { return k < s_.size() && s_[k] >= '0' && s_[k] <= '9'; };
    if (i_ < s_.size() && s_[i_] == '-') ++i_;
    if (!digit(i_)) return fail("invalid value");
    if (s_[i_] == '0') {
      ++i_;
      if (digit(i_)) return fail("leading zero");
    } else {
      while (digit(i_)) ++i_;
    }
    if (i_ < s_.size() && s_[i_] == '.') {
      ++i_;
      if (!digit(i_)) return fail("digit expected after '.'");
      while (digit(i_)) ++i_;
    }
    if (i_ < s_.size() && (s_[i_] == 'e' || s_[i_] == 'E')) {
      ++i_;
      if (i_ < s_.size() && (s_[i_] == '+' || s_[i_] == '-')) ++i_;
      if (!digit(i_)) return fail("digit expected in exponent");
      while (digit(i_)) ++i_;
    }
    const char* first = s_.data() + start;
    const char* last = s_.data() + i_;
    const auto [ptr, ec] = std::from_chars(first, last, out);
    if (ec == std::errc::result_out_of_range) {
      // from_chars reports underflow (1e-400) the same way: that is 0, not an error.
      bool nonzero = false;
      for (const char* q = first; q < last && *q != 'e' && *q != 'E'; ++q) {
        if (*q >= '1' && *q <= '9') nonzero = true;
      }
      const std::string_view text(first, static_cast<std::size_t>(last - first));
      const std::size_t e = text.find_first_of("eE");
      const bool negative_exponent =
          e != std::string_view::npos && e + 1 < text.size() && text[e + 1] == '-';
      if (nonzero && !negative_exponent) return fail("number out of range");
      out = 0.0;
      return true;
    }
    if (ec != std::errc() || ptr != last) return fail("invalid number");
    return true;
  }

  std::string_view s_;
  ParseLimits limits_;
  std::size_t i_ = 0;
  std::string message_;
};

void append_escaped(std::string& out, std::string_view s) {
  out.push_back('"');
  for (const char c : s) {
    const auto u = static_cast<unsigned char>(c);
    switch (c) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (u < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned>(u));
          out += buf;
        } else {
          out.push_back(c);
        }
    }
  }
  out.push_back('"');
}

}  // namespace

std::optional<Value> parse(std::string_view text, std::string* error, ParseLimits limits) {
  if (!valid_utf8(text)) {
    if (error != nullptr) *error = "input is not valid UTF-8";
    return std::nullopt;
  }
  Parser p(text, limits);
  auto v = p.run();
  if (!v && error != nullptr) *error = p.message();
  return v;
}

std::string quote(std::string_view s) {
  std::string out;
  append_escaped(out, s);
  return out;
}

void Writer::separator() {
  if (after_key_) {
    after_key_ = false;
    return;
  }
  if (!first_[depth_]) out_.push_back(',');
  first_[depth_] = false;
}

Writer& Writer::begin_object() {
  separator();
  out_.push_back('{');
  if (depth_ < 32) ++depth_;
  first_[depth_] = true;
  return *this;
}

Writer& Writer::end_object() {
  out_.push_back('}');
  if (depth_ > 0) --depth_;
  return *this;
}

Writer& Writer::begin_array() {
  separator();
  out_.push_back('[');
  if (depth_ < 32) ++depth_;
  first_[depth_] = true;
  return *this;
}

Writer& Writer::end_array() {
  out_.push_back(']');
  if (depth_ > 0) --depth_;
  return *this;
}

Writer& Writer::key(std::string_view k) {
  separator();
  append_escaped(out_, k);
  out_.push_back(':');
  after_key_ = true;
  return *this;
}

Writer& Writer::string(std::string_view s) {
  separator();
  append_escaped(out_, s);
  return *this;
}

Writer& Writer::boolean(bool b) {
  separator();
  out_ += b ? "true" : "false";
  return *this;
}

Writer& Writer::null() {
  separator();
  out_ += "null";
  return *this;
}

Writer& Writer::integer(std::int64_t v) {
  separator();
  char buf[24];
  const auto r = std::to_chars(buf, buf + sizeof buf, v);
  out_.append(buf, r.ptr);
  return *this;
}

Writer& Writer::uinteger(std::uint64_t v) {
  separator();
  char buf[24];
  const auto r = std::to_chars(buf, buf + sizeof buf, v);
  out_.append(buf, r.ptr);
  return *this;
}

Writer& Writer::number(double v, int decimals) {
  separator();
  if (!std::isfinite(v)) {
    out_ += "null";
    return *this;
  }
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof buf, v, std::chars_format::fixed, decimals);
  if (r.ec != std::errc()) {  // |v| too large for 64 characters in fixed notation
    const auto g = std::to_chars(buf, buf + sizeof buf, v);
    out_.append(buf, g.ptr);
    return *this;
  }
  char* end = r.ptr;
  if (decimals > 0) {
    while (end > buf && end[-1] == '0') --end;
    if (end > buf && end[-1] == '.') --end;
  }
  std::string_view text(buf, static_cast<std::size_t>(end - buf));
  if (text == "-0") text = "0";
  out_.append(text);
  return *this;
}

Writer& Writer::number_exact(double v) {
  separator();
  if (!std::isfinite(v)) {
    out_ += "null";
    return *this;
  }
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof buf, v);
  out_.append(buf, r.ptr);
  return *this;
}

namespace {

void write_value(Writer& w, const Value& v) {
  switch (v.type) {
    case Value::Type::kNull:
      w.null();
      break;
    case Value::Type::kBool:
      w.boolean(v.boolean);
      break;
    case Value::Type::kNumber:
      w.number_exact(v.number);
      break;
    case Value::Type::kString:
      w.string(v.string);
      break;
    case Value::Type::kArray:
      w.begin_array();
      for (const Value& item : v.items) write_value(w, item);
      w.end_array();
      break;
    case Value::Type::kObject:
      w.begin_object();
      for (std::size_t i = 0; i < v.items.size() && i < v.keys.size(); ++i) {
        w.key(v.keys[i]);
        write_value(w, v.items[i]);
      }
      w.end_object();
      break;
  }
}

}  // namespace

std::string write(const Value& v) {
  std::string out;
  Writer w(out);
  write_value(w, v);
  return out;
}

}  // namespace rcs::bridge::json
