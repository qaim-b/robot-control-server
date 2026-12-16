// Minimal JSON (RFC 8259) for the live-viewer protocol: a strict parser for the small command
// objects viewers send, and a writer for the messages the bridge sends.
//
// The parser takes untrusted text. It never throws on input, and it refuses rather than
// guesses: no comments, no trailing commas, no leading zeros, no lone surrogates, no control
// characters in strings, no duplicate object keys, no numbers that overflow a double, nesting at
// most ParseLimits::max_depth. The input must be valid UTF-8.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rcs::bridge::json {

struct Value {
  enum class Type : std::uint8_t { kNull, kBool, kNumber, kString, kArray, kObject };
  Type type = Type::kNull;
  bool boolean = false;
  double number = 0.0;
  std::string string;
  std::vector<Value> items;       // array elements, or object member values
  std::vector<std::string> keys;  // object member names, parallel to `items`

  bool is_null() const noexcept { return type == Type::kNull; }
  bool is_object() const noexcept { return type == Type::kObject; }
  bool is_string() const noexcept { return type == Type::kString; }
  // Member `key` of an object, or nullptr (also for non-objects).
  const Value* find(std::string_view key) const noexcept;
};

struct ParseLimits {
  std::size_t max_depth = 16;
};

// nullopt on any error; `error` (if given) says what and where.
std::optional<Value> parse(std::string_view text, std::string* error = nullptr,
                           ParseLimits limits = {});

// Appends compact JSON to a string. The caller is responsible for a well-formed sequence of
// calls (a key before every value inside an object); nesting is limited to 32 levels.
class Writer {
 public:
  explicit Writer(std::string& out) : out_(out) {}

  Writer& begin_object();
  Writer& end_object();
  Writer& begin_array();
  Writer& end_array();
  Writer& key(std::string_view k);

  Writer& string(std::string_view s);  // escaped; s must be UTF-8
  Writer& boolean(bool b);
  Writer& null();
  Writer& integer(std::int64_t v);
  Writer& uinteger(std::uint64_t v);
  // Fixed-point with at most `decimals` digits after the point, trailing zeros removed
  // (1.500000 -> 1.5, 2.000 -> 2, -0.0000001 at 6 decimals -> 0). NaN and infinities have no
  // JSON form and are written as null.
  Writer& number(double v, int decimals = 6);
  // The shortest text that reads back to exactly `v` (non-finite: null).
  Writer& number_exact(double v);

 private:
  void separator();

  std::string& out_;
  // first_[d]: no element written yet at depth d; after_key_: the next value follows a key.
  bool first_[33] = {true};
  int depth_ = 0;
  bool after_key_ = false;
};

// `s` as a quoted JSON string.
std::string quote(std::string_view s);

// Compact JSON for a parsed value. Numbers use the shortest form that reads back to the same
// double, so parse(write(v)) == v.
std::string write(const Value& v);

}  // namespace rcs::bridge::json
