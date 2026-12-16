#include "rcs/obs/metrics.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <stdexcept>
#include <string>

namespace rcs::obs {
namespace {

bool valid_metric_name(std::string_view name) {
  if (name.empty()) {
    return false;
  }
  for (std::size_t i = 0; i < name.size(); ++i) {
    const char c = name[i];
    const bool alpha = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || c == ':';
    const bool digit = c >= '0' && c <= '9';
    if (!(alpha || (i > 0 && digit))) {
      return false;
    }
  }
  return true;
}

bool valid_label_name(std::string_view name) {
  if (name.empty() || name.substr(0, 2) == "__") {
    return false;
  }
  for (std::size_t i = 0; i < name.size(); ++i) {
    const char c = name[i];
    const bool alpha = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
    const bool digit = c >= '0' && c <= '9';
    if (!(alpha || (i > 0 && digit))) {
      return false;
    }
  }
  return true;
}

const char* type_name(MetricType type) {
  switch (type) {
    case MetricType::kCounter:
      return "counter";
    case MetricType::kGauge:
      return "gauge";
    case MetricType::kHistogram:
      return "histogram";
  }
  return "untyped";
}

void append_escaped(std::string& out, std::string_view text, bool escape_quotes) {
  for (const char c : text) {
    if (c == '\\') {
      out += "\\\\";
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '"' && escape_quotes) {
      out += "\\\"";
    } else {
      out += c;
    }
  }
}

// {a="x",b="y"} plus an optional trailing le label; nothing at all when there are no labels.
void append_labels(std::string& out, const Labels& labels, const char* le = nullptr) {
  if (labels.empty() && le == nullptr) {
    return;
  }
  out += '{';
  bool first = true;
  for (const auto& [key, value] : labels) {
    if (!first) {
      out += ',';
    }
    first = false;
    out += key;
    out += "=\"";
    append_escaped(out, value, true);
    out += '"';
  }
  if (le != nullptr) {
    if (!first) {
      out += ',';
    }
    out += "le=\"";
    out += le;
    out += '"';
  }
  out += '}';
}

void append_sample(std::string& out, std::string_view name, std::string_view suffix,
                   const Labels& labels, double value, const char* le = nullptr) {
  out += name;
  out += suffix;
  append_labels(out, labels, le);
  out += ' ';
  out += format_value(value);
  out += '\n';
}

std::vector<double> checked_bounds(std::vector<double> bounds) {
  if (bounds.empty()) {
    return MetricsRegistry::default_latency_bounds();
  }
  for (std::size_t i = 0; i < bounds.size(); ++i) {
    if (!(bounds[i] > 0.0) || !std::isfinite(bounds[i]) ||
        (i > 0 && !(bounds[i] > bounds[i - 1]))) {
      throw std::invalid_argument("histogram bounds must be finite, positive and increasing");
    }
  }
  return bounds;
}

void append_histogram(std::string& out, std::string_view name, const Labels& labels,
                      const rt::LatencyHistogram& histogram, const std::vector<double>& bounds) {
  const rt::HistogramSnapshot snap = histogram.snapshot();
  // A fine bucket [lower, upper) counts toward le=b only if all of it is <= b. The one fine
  // bucket that straddles b (at most 1/32 of b wide) is counted in the next bound instead, so
  // each exported count is exact for "value <= b" up to that one bucket, and always cumulative.
  std::uint64_t cumulative = 0;
  std::size_t index = 0;
  for (const double bound_s : bounds) {
    const double bound_ns = bound_s * 1e9;
    while (index < snap.buckets.size() &&
           static_cast<double>(rt::LatencyHistogram::bucket_upper(index) - 1U) <= bound_ns) {
      cumulative += snap.buckets[index];
      ++index;
    }
    const std::string le = format_value(bound_s);
    append_sample(out, name, "_bucket", labels, static_cast<double>(cumulative), le.c_str());
  }
  const std::uint64_t total = snap.total();
  append_sample(out, name, "_bucket", labels, static_cast<double>(total), "+Inf");
  append_sample(out, name, "_sum", labels, static_cast<double>(snap.sum_ns) * 1e-9);
  append_sample(out, name, "_count", labels, static_cast<double>(total));
}

}  // namespace

std::string format_value(double value) {
  if (std::isnan(value)) {
    return "NaN";
  }
  if (std::isinf(value)) {
    return value > 0 ? "+Inf" : "-Inf";
  }
  char buf[64];
  std::to_chars_result result{};
  if (value == std::trunc(value) && std::abs(value) < 1e15) {
    result = std::to_chars(buf, buf + sizeof buf, static_cast<long long>(value));
  } else {
    result = std::to_chars(buf, buf + sizeof buf, value);  // shortest round-trip form
  }
  return std::string(buf, result.ptr);
}

const std::vector<double>& MetricsRegistry::default_latency_bounds() {
  static const std::vector<double> bounds{1e-6, 2.5e-6, 5e-6,   1e-5, 2.5e-5, 5e-5,   1e-4, 2.5e-4,
                                          5e-4, 1e-3,   2.5e-3, 5e-3, 1e-2,   2.5e-2, 5e-2, 1e-1};
  return bounds;
}

MetricsRegistry::Series& MetricsRegistry::add_series(std::string_view name, std::string_view help,
                                                     MetricType type, Labels labels) {
  if (!valid_metric_name(name)) {
    throw std::invalid_argument("invalid metric name '" + std::string(name) + "'");
  }
  for (const auto& [key, value] : labels) {
    if (!valid_label_name(key) || (type == MetricType::kHistogram && key == "le")) {
      throw std::invalid_argument("invalid label name '" + key + "' on " + std::string(name));
    }
  }
  std::sort(labels.begin(), labels.end());
  for (std::size_t i = 1; i < labels.size(); ++i) {
    if (labels[i].first == labels[i - 1].first) {
      throw std::invalid_argument("duplicate label '" + labels[i].first + "' on " +
                                  std::string(name));
    }
  }
  // Histograms own the _bucket/_sum/_count names, so no other family may use them.
  for (const Family& f : families_) {
    if (f.type == MetricType::kHistogram && f.name != name) {
      for (const char* suffix : {"_bucket", "_sum", "_count"}) {
        if (name == f.name + suffix) {
          throw std::invalid_argument("metric name '" + std::string(name) +
                                      "' collides with histogram " + f.name);
        }
      }
    }
  }

  auto it = std::find_if(families_.begin(), families_.end(),
                         [&](const Family& f) { return f.name == name; });
  if (it == families_.end()) {
    families_.push_back(Family{std::string(name), std::string(help), type, {}});
    it = families_.end() - 1;
  } else {
    if (it->type != type) {
      throw std::invalid_argument("metric '" + std::string(name) +
                                  "' already registered with another type");
    }
    if (it->help != help) {
      throw std::invalid_argument("metric '" + std::string(name) +
                                  "' already registered with another help text");
    }
    for (const Series& s : it->series) {
      if (s.labels == labels) {
        throw std::invalid_argument("duplicate series for metric '" + std::string(name) + "'");
      }
    }
  }
  it->series.push_back(Series{});
  it->series.back().labels = std::move(labels);
  return it->series.back();
}

Counter& MetricsRegistry::counter(std::string_view name, std::string_view help, Labels labels) {
  const std::lock_guard lock(mutex_);
  Series& s = add_series(name, help, MetricType::kCounter, std::move(labels));
  s.counter = std::make_unique<Counter>();
  return *s.counter;
}

Gauge& MetricsRegistry::gauge(std::string_view name, std::string_view help, Labels labels) {
  const std::lock_guard lock(mutex_);
  Series& s = add_series(name, help, MetricType::kGauge, std::move(labels));
  s.gauge = std::make_unique<Gauge>();
  return *s.gauge;
}

Histogram& MetricsRegistry::histogram(std::string_view name, std::string_view help, Labels labels,
                                      std::vector<double> bounds_s) {
  std::vector<double> bounds = checked_bounds(std::move(bounds_s));
  const std::lock_guard lock(mutex_);
  Series& s = add_series(name, help, MetricType::kHistogram, std::move(labels));
  s.histogram = std::make_unique<Histogram>();
  s.bounds_s = std::move(bounds);
  return *s.histogram;
}

void MetricsRegistry::counter_fn(std::string_view name, std::string_view help, Labels labels,
                                 std::function<double()> read) {
  if (!read) {
    throw std::invalid_argument("counter_fn: empty read function");
  }
  const std::lock_guard lock(mutex_);
  add_series(name, help, MetricType::kCounter, std::move(labels)).read = std::move(read);
}

void MetricsRegistry::gauge_fn(std::string_view name, std::string_view help, Labels labels,
                               std::function<double()> read) {
  if (!read) {
    throw std::invalid_argument("gauge_fn: empty read function");
  }
  const std::lock_guard lock(mutex_);
  add_series(name, help, MetricType::kGauge, std::move(labels)).read = std::move(read);
}

void MetricsRegistry::histogram_view(std::string_view name, std::string_view help, Labels labels,
                                     const rt::LatencyHistogram& histogram,
                                     std::vector<double> bounds_s) {
  std::vector<double> bounds = checked_bounds(std::move(bounds_s));
  const std::lock_guard lock(mutex_);
  Series& s = add_series(name, help, MetricType::kHistogram, std::move(labels));
  s.histogram_ref = &histogram;
  s.bounds_s = std::move(bounds);
}

std::string MetricsRegistry::render() const {
  std::string out;
  render_to(out);
  return out;
}

void MetricsRegistry::render_to(std::string& out) const {
  const std::lock_guard lock(mutex_);
  for (const Family& family : families_) {
    out += "# HELP ";
    out += family.name;
    out += ' ';
    append_escaped(out, family.help, false);
    out += "\n# TYPE ";
    out += family.name;
    out += ' ';
    out += type_name(family.type);
    out += '\n';
    for (const Series& s : family.series) {
      if (family.type == MetricType::kHistogram) {
        const rt::LatencyHistogram& h = s.histogram ? s.histogram->data() : *s.histogram_ref;
        append_histogram(out, family.name, s.labels, h, s.bounds_s);
        continue;
      }
      double value = 0.0;
      if (s.counter) {
        value = static_cast<double>(s.counter->value());
      } else if (s.gauge) {
        value = s.gauge->value();
      } else if (s.read) {
        value = s.read();
      }
      append_sample(out, family.name, "", s.labels, value);
    }
  }
}

void register_timing_metrics(MetricsRegistry& registry, const rt::TimingStats& stats) {
  registry.histogram_view("rcs_loop_wakeup_latency_seconds",
                          "RT loop wake-up latency: actual minus scheduled wake-up time "
                          "(clock_nanosleep TIMER_ABSTIME), after warm-up.",
                          {}, stats.wakeup_latency);
  registry.histogram_view("rcs_loop_duration_seconds",
                          "RT loop body duration from wake-up to the end of the cycle, after "
                          "warm-up.",
                          {}, stats.loop_duration);
  registry.counter_fn(
      "rcs_loop_cycles_total", "RT loop cycles completed (warm-up included).", {},
      [&stats] { return static_cast<double>(stats.cycles.load(std::memory_order_relaxed)); });
  registry.counter_fn(
      "rcs_loop_overruns_total",
      "RT loop cycles whose body ended after the next cycle's deadline (warm-up included).", {},
      [&stats] { return static_cast<double>(stats.overruns.load(std::memory_order_relaxed)); });
  registry.counter_fn(
      "rcs_loop_missed_periods_total",
      "Period boundaries the RT loop skipped to get back on schedule after overruns.", {},
      [&stats] {
        return static_cast<double>(stats.missed_periods.load(std::memory_order_relaxed));
      });
  registry.gauge_fn(
      "rcs_rt_page_faults_after_warmup",
      "Page faults taken by the RT thread since the end of warm-up (-1 before warm-up ends).",
      {{"type", "minor"}}, [&stats] {
        return static_cast<double>(stats.minor_faults_after_warmup.load(std::memory_order_relaxed));
      });
  registry.gauge_fn(
      "rcs_rt_page_faults_after_warmup",
      "Page faults taken by the RT thread since the end of warm-up (-1 before warm-up ends).",
      {{"type", "major"}}, [&stats] {
        return static_cast<double>(stats.major_faults_after_warmup.load(std::memory_order_relaxed));
      });
}

}  // namespace rcs::obs
