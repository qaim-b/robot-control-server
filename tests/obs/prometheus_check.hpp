// A strict checker for the Prometheus text exposition format (0.0.4), used by the metrics tests.
//
// Rules checked:
//   - the text ends with a newline; every line is a HELP, TYPE, other comment or sample line
//   - per metric family: at most one HELP and one TYPE, TYPE before the first sample, and all
//     of the family's lines contiguous (a family never reappears after another one started)
//   - sample lines: valid metric name, valid label names, correctly quoted/escaped label values,
//     a float value (+Inf, -Inf and NaN allowed); no duplicate series
//   - counters: name ends in _total, value >= 0
//   - histograms: only <name>_bucket/_sum/_count samples; per label set: le strictly increasing,
//     bucket counts cumulative (non-decreasing), the last bucket is le="+Inf", _count present
//     and equal to the +Inf bucket, _sum present
#pragma once

#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace rcs::testing {

struct PromSample {
  std::string name;
  std::map<std::string, std::string> labels;
  double value{0.0};
};

struct PromFamily {
  std::string name;
  std::string help;
  std::string type;
  int help_lines{0};
  int type_lines{0};
  std::vector<PromSample> samples;
};

struct PromCheck {
  std::vector<std::string> errors;
  std::map<std::string, PromFamily> families;
  std::vector<PromSample> samples;

  [[nodiscard]] bool ok() const { return errors.empty(); }
  [[nodiscard]] std::string report() const {
    std::string out;
    for (const auto& e : errors) {
      out += e + "\n";
    }
    return out;
  }
  /// Value of the first sample with this name whose labels include `labels`. NaN if none.
  [[nodiscard]] double value(const std::string& name,
                             const std::map<std::string, std::string>& labels = {}) const {
    for (const auto& s : samples) {
      if (s.name != name) {
        continue;
      }
      bool match = true;
      for (const auto& [k, v] : labels) {
        const auto it = s.labels.find(k);
        match = match && it != s.labels.end() && it->second == v;
      }
      if (match) {
        return s.value;
      }
    }
    return std::nan("");
  }
};

namespace prom_detail {

inline bool name_char(char c, bool first, bool colon_ok) {
  const bool alpha =
      (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || (colon_ok && c == ':');
  return alpha || (!first && c >= '0' && c <= '9');
}

inline bool valid_name(const std::string& n, bool colon_ok) {
  if (n.empty()) {
    return false;
  }
  for (std::size_t i = 0; i < n.size(); ++i) {
    if (!name_char(n[i], i == 0, colon_ok)) {
      return false;
    }
  }
  return true;
}

inline bool parse_value(const std::string& text, double& out) {
  if (text == "+Inf" || text == "Inf") {
    out = std::numeric_limits<double>::infinity();
    return true;
  }
  if (text == "-Inf") {
    out = -std::numeric_limits<double>::infinity();
    return true;
  }
  if (text == "NaN") {
    out = std::numeric_limits<double>::quiet_NaN();
    return true;
  }
  if (text.empty()) {
    return false;
  }
  char* end = nullptr;
  out = std::strtod(text.c_str(), &end);
  return end == text.c_str() + text.size() && std::isfinite(out);
}

// Parses `name{a="x",b="y"} value` into `s`. Returns an error message or "".
inline std::string parse_sample(const std::string& line, PromSample& s) {
  std::size_t i = 0;
  while (i < line.size() && line[i] != '{' && line[i] != ' ') {
    ++i;
  }
  s.name = line.substr(0, i);
  if (!valid_name(s.name, true)) {
    return "invalid metric name '" + s.name + "'";
  }
  if (i < line.size() && line[i] == '{') {
    ++i;
    while (true) {
      if (i < line.size() && line[i] == '}') {
        ++i;
        break;
      }
      std::size_t eq = line.find('=', i);
      if (eq == std::string::npos) {
        return "label without '='";
      }
      const std::string key = line.substr(i, eq - i);
      if (!valid_name(key, false)) {
        return "invalid label name '" + key + "'";
      }
      i = eq + 1;
      if (i >= line.size() || line[i] != '"') {
        return "label value not quoted";
      }
      ++i;
      std::string value;
      bool closed = false;
      while (i < line.size()) {
        const char c = line[i++];
        if (c == '\\') {
          if (i >= line.size()) {
            return "dangling escape";
          }
          const char e = line[i++];
          if (e == 'n') {
            value += '\n';
          } else if (e == '\\' || e == '"') {
            value += e;
          } else {
            return std::string("invalid escape \\") + e;
          }
        } else if (c == '"') {
          closed = true;
          break;
        } else if (c == '\n') {
          return "raw newline in label value";
        } else {
          value += c;
        }
      }
      if (!closed) {
        return "unterminated label value";
      }
      if (s.labels.count(key) != 0) {
        return "duplicate label '" + key + "'";
      }
      s.labels[key] = value;
      if (i < line.size() && line[i] == ',') {
        ++i;
      } else if (i < line.size() && line[i] == '}') {
        continue;
      } else {
        return "expected ',' or '}' in label set";
      }
    }
  }
  if (i >= line.size() || line[i] != ' ') {
    return "missing space before value";
  }
  ++i;
  std::string value_text = line.substr(i);
  const std::size_t space = value_text.find(' ');  // optional timestamp
  if (space != std::string::npos) {
    value_text = value_text.substr(0, space);
  }
  if (!parse_value(value_text, s.value)) {
    return "invalid value '" + value_text + "'";
  }
  return {};
}

inline std::string family_of(const std::string& sample,
                             const std::map<std::string, PromFamily>& f) {
  if (f.count(sample) != 0) {
    return sample;
  }
  for (const char* suffix : {"_bucket", "_sum", "_count"}) {
    const std::string suf = suffix;
    if (sample.size() > suf.size() &&
        sample.compare(sample.size() - suf.size(), suf.size(), suf) == 0) {
      const std::string base = sample.substr(0, sample.size() - suf.size());
      const auto it = f.find(base);
      if (it != f.end() && it->second.type == "histogram") {
        return base;
      }
    }
  }
  return {};
}

inline std::string series_key(const PromSample& s, bool drop_le) {
  std::string key = s.name + "{";
  for (const auto& [k, v] : s.labels) {
    if (drop_le && k == "le") {
      continue;
    }
    key += k + "=" + v + ",";
  }
  return key + "}";
}

}  // namespace prom_detail

inline PromCheck check_prometheus_text(const std::string& text) {
  using namespace prom_detail;
  PromCheck r;
  if (text.empty() || text.back() != '\n') {
    r.errors.push_back("text must end with a newline");
  }
  std::set<std::string> finished;  // families whose block has ended
  std::string current;
  std::set<std::string> series;
  auto enter_family = [&](const std::string& name, int line_no) {
    if (name == current) {
      return;
    }
    if (finished.count(name) != 0) {
      r.errors.push_back("line " + std::to_string(line_no) + ": family '" + name +
                         "' appears again after another family");
    }
    if (!current.empty()) {
      finished.insert(current);
    }
    current = name;
  };

  std::istringstream in(text);
  std::string line;
  int line_no = 0;
  while (std::getline(in, line)) {
    ++line_no;
    const std::string where = "line " + std::to_string(line_no) + ": ";
    if (line.empty()) {
      continue;
    }
    if (line[0] == '#') {
      std::istringstream words(line);
      std::string hash;
      std::string kind;
      std::string name;
      words >> hash >> kind >> name;
      if (kind != "HELP" && kind != "TYPE") {
        continue;  // plain comment
      }
      if (!valid_name(name, true)) {
        r.errors.push_back(where + "invalid name in " + kind);
        continue;
      }
      enter_family(name, line_no);
      PromFamily& fam = r.families[name];
      fam.name = name;
      if (kind == "HELP") {
        ++fam.help_lines;
        const std::size_t start = line.find(name) + name.size();
        fam.help = start < line.size() ? line.substr(start + 1) : "";
      } else {
        ++fam.type_lines;
        std::string type;
        words >> type;
        if (type != "counter" && type != "gauge" && type != "histogram" && type != "summary" &&
            type != "untyped") {
          r.errors.push_back(where + "unknown type '" + type + "'");
        }
        if (!fam.samples.empty()) {
          r.errors.push_back(where + "TYPE after samples of " + name);
        }
        fam.type = type;
      }
      if (fam.help_lines > 1 || fam.type_lines > 1) {
        r.errors.push_back(where + "repeated " + kind + " for " + name);
      }
      continue;
    }
    PromSample s;
    const std::string err = parse_sample(line, s);
    if (!err.empty()) {
      r.errors.push_back(where + err);
      continue;
    }
    const std::string fam_name = family_of(s.name, r.families);
    if (fam_name.empty() || r.families[fam_name].type.empty()) {
      r.errors.push_back(where + "sample '" + s.name + "' before its TYPE line");
      continue;
    }
    enter_family(fam_name, line_no);
    PromFamily& fam = r.families[fam_name];
    if (fam.type == "histogram" && s.name == fam_name) {
      r.errors.push_back(where + "histogram sample without _bucket/_sum/_count");
    }
    if (fam.type == "histogram" && s.name == fam_name + "_bucket" && s.labels.count("le") == 0) {
      r.errors.push_back(where + "bucket without le label");
    }
    if (fam.type == "counter") {
      if (fam_name.size() < 6 || fam_name.substr(fam_name.size() - 6) != "_total") {
        r.errors.push_back(where + "counter name does not end in _total");
      }
      if (!(s.value >= 0.0)) {
        r.errors.push_back(where + "counter value is negative or NaN");
      }
    }
    if (!series.insert(series_key(s, false)).second) {
      r.errors.push_back(where + "duplicate series " + series_key(s, false));
    }
    fam.samples.push_back(s);
    r.samples.push_back(s);
  }

  // Histogram structure, per label set.
  for (const auto& [name, fam] : r.families) {
    if (fam.type.empty()) {
      r.errors.push_back("family " + name + " has HELP but no TYPE");
    }
    if (fam.type != "histogram") {
      continue;
    }
    std::map<std::string, std::vector<const PromSample*>> buckets;
    std::map<std::string, const PromSample*> sums;
    std::map<std::string, const PromSample*> counts;
    for (const auto& s : fam.samples) {
      PromSample base = s;
      base.name = name;
      const std::string key = series_key(base, true);
      if (s.name == name + "_bucket") {
        buckets[key].push_back(&s);
      } else if (s.name == name + "_sum") {
        sums[key] = &s;
      } else if (s.name == name + "_count") {
        counts[key] = &s;
      }
    }
    for (const auto& [key, list] : buckets) {
      double prev_le = -std::numeric_limits<double>::infinity();
      double prev_count = 0.0;
      for (const PromSample* b : list) {
        double le = 0.0;
        if (!parse_value(b->labels.at("le"), le) && b->labels.at("le") != "+Inf") {
          r.errors.push_back(key + ": bad le '" + b->labels.at("le") + "'");
          continue;
        }
        if (!(le > prev_le)) {
          r.errors.push_back(key + ": le not strictly increasing at " + b->labels.at("le"));
        }
        if (b->value < prev_count) {
          r.errors.push_back(key + ": bucket counts not cumulative at le=" + b->labels.at("le"));
        }
        prev_le = le;
        prev_count = b->value;
      }
      if (list.empty() || list.back()->labels.at("le") != "+Inf") {
        r.errors.push_back(key + ": last bucket is not le=\"+Inf\"");
      }
      if (counts.count(key) == 0) {
        r.errors.push_back(key + ": missing _count");
      } else if (!list.empty() && counts[key]->value != list.back()->value) {
        r.errors.push_back(key + ": _count != +Inf bucket");
      }
      if (sums.count(key) == 0) {
        r.errors.push_back(key + ": missing _sum");
      }
    }
    if (buckets.empty()) {
      r.errors.push_back(name + ": histogram without buckets");
    }
  }
  return r;
}

}  // namespace rcs::testing
