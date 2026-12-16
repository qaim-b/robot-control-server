// Tiny pretty-printing JSON writer for benchmark results (no third-party JSON library needed).
#pragma once

#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

namespace rcs::bench {

class JsonWriter {
 public:
  JsonWriter() { open('{'); }

  void begin_object(std::string_view key) {
    write_key(key);
    open('{');
  }
  void begin_object() {
    separator();
    open('{');
  }
  void end_object() { close('}'); }
  void begin_array(std::string_view key) {
    write_key(key);
    open('[');
  }
  void end_array() { close(']'); }

  void field(std::string_view key, std::string_view value) {
    write_key(key);
    write_string(value);
  }
  void field(std::string_view key, const char* value) { field(key, std::string_view(value)); }
  void field(std::string_view key, bool value) {
    write_key(key);
    out_ += value ? "true" : "false";
  }
  void field(std::string_view key, double value) {
    write_key(key);
    write_double(value);
  }
  void field(std::string_view key, std::int64_t value) {
    write_key(key);
    out_ += std::to_string(value);
  }
  void field(std::string_view key, std::uint64_t value) {
    write_key(key);
    out_ += std::to_string(value);
  }
  void field(std::string_view key, int value) { field(key, static_cast<std::int64_t>(value)); }

  /// Appends a compact array of unsigned integers, e.g. [lower, upper, count], to an array.
  void row(const std::vector<std::uint64_t>& values) {
    separator();
    out_ += '[';
    for (std::size_t i = 0; i < values.size(); ++i) {
      if (i != 0) {
        out_ += ", ";
      }
      out_ += std::to_string(values[i]);
    }
    out_ += ']';
  }

  /// Closes the root object and returns the document.
  std::string finish() {
    while (!first_.empty()) {
      close(stack_.back());
    }
    out_ += '\n';
    return out_;
  }

  /// Writes the document to `path` ("-" = stdout). Returns false on I/O error.
  bool write_file(const std::string& path) {
    const std::string doc = finish();
    if (path == "-") {
      std::fputs(doc.c_str(), stdout);
      return true;
    }
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (f == nullptr) {
      return false;
    }
    const bool ok = std::fwrite(doc.data(), 1, doc.size(), f) == doc.size();
    return std::fclose(f) == 0 && ok;
  }

 private:
  void open(char bracket) {
    out_ += bracket;
    first_.push_back(true);
    stack_.push_back(bracket == '{' ? '}' : ']');
  }
  void close(char bracket) {
    const bool empty = first_.back();
    first_.pop_back();
    stack_.pop_back();
    if (!empty) {
      newline();
    }
    out_ += bracket;
  }
  void separator() {
    if (!first_.back()) {
      out_ += ',';
    }
    first_.back() = false;
    newline();
  }
  void newline() {
    out_ += '\n';
    out_.append(2 * first_.size(), ' ');
  }
  void write_key(std::string_view key) {
    separator();
    write_string(key);
    out_ += ": ";
  }
  void write_string(std::string_view s) {
    out_ += '"';
    for (const char c : s) {
      switch (c) {
        case '"':
          out_ += "\\\"";
          break;
        case '\\':
          out_ += "\\\\";
          break;
        case '\n':
          out_ += "\\n";
          break;
        case '\t':
          out_ += "\\t";
          break;
        default:
          if (static_cast<unsigned char>(c) < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned>(c));
            out_ += buf;
          } else {
            out_ += c;
          }
      }
    }
    out_ += '"';
  }
  void write_double(double v) {
    if (!std::isfinite(v)) {
      out_ += "null";
      return;
    }
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.6g", v);
    out_ += buf;
  }

  std::string out_;
  std::vector<bool> first_;
  std::vector<char> stack_;
};

}  // namespace rcs::bench
