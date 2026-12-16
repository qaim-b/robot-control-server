// Metrics registry: RT-safe on the write side, rendered in Prometheus text format by a non-RT
// exporter (rcs/obs/metrics_http.hpp serves it on GET /metrics).
//
// Two halves:
//   - Registration (startup, non-RT; allocates, takes a mutex): counter(), gauge(), histogram()
//     return references to metric objects owned by the registry, whose addresses never change.
//     counter_fn()/gauge_fn()/histogram_view() expose values that already live elsewhere (the RT
//     loop's TimingStats, ring depths) through a read function called at scrape time.
//   - Writing (any thread, including the RT thread): Counter::inc, Gauge::set and
//     Histogram::observe_ns are single atomic operations (Histogram: LatencyHistogram::record,
//     single writer). No allocation, no lock, no syscall.
// render() (non-RT) walks the registry under its mutex and reads every value with relaxed loads.
// The RT thread never touches the mutex.
//
// Output follows the Prometheus text exposition format 0.0.4:
//   # HELP <name> <help>          (help escaped: \\ and \n)
//   # TYPE <name> counter|gauge|histogram
//   <name>{label="value",...} <value>
// one HELP/TYPE block per metric name, all series of a name together. Histograms emit
// <name>_bucket{le="..."} lines with cumulative counts ending in le="+Inf", then <name>_sum and
// <name>_count. Latency histograms are recorded in ns and exported in seconds (base units).
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "rcs/rt/timing_stats.hpp"

namespace rcs::obs {

using Labels = std::vector<std::pair<std::string, std::string>>;

/// Shared help texts for metric names that several components register series under.
inline constexpr const char* kQueueDepthHelp =
    "Items waiting in an inter-thread queue (approximate, read at scrape time).";
inline constexpr const char* kQueueCapacityHelp = "Capacity of an inter-thread queue.";

/// Monotonic counter. inc() is a relaxed fetch_add: safe from any number of threads, RT-safe.
class Counter {
 public:
  void inc(std::uint64_t n = 1) noexcept { value_.fetch_add(n, std::memory_order_relaxed); }
  [[nodiscard]] std::uint64_t value() const noexcept {
    return value_.load(std::memory_order_relaxed);
  }

 private:
  std::atomic<std::uint64_t> value_{0};
};

/// Value that goes up and down. set() is a relaxed store: RT-safe.
class Gauge {
 public:
  void set(double v) noexcept { value_.store(v, std::memory_order_relaxed); }
  [[nodiscard]] double value() const noexcept { return value_.load(std::memory_order_relaxed); }

 private:
  std::atomic<double> value_{0.0};
  static_assert(std::atomic<double>::is_always_lock_free);
};

/// Latency histogram owned by the registry. observe_ns() is LatencyHistogram::record: RT-safe,
/// but single writer (one thread per histogram).
class Histogram {
 public:
  void observe_ns(std::int64_t ns) noexcept { data_.record(ns); }
  [[nodiscard]] const rt::LatencyHistogram& data() const noexcept { return data_; }

 private:
  rt::LatencyHistogram data_;
};

enum class MetricType { kCounter, kGauge, kHistogram };

class MetricsRegistry {
 public:
  MetricsRegistry() = default;
  MetricsRegistry(const MetricsRegistry&) = delete;
  MetricsRegistry& operator=(const MetricsRegistry&) = delete;
  MetricsRegistry(MetricsRegistry&&) = delete;
  MetricsRegistry& operator=(MetricsRegistry&&) = delete;
  ~MetricsRegistry() = default;

  // All registration functions throw std::invalid_argument for an invalid metric or label name,
  // for a name already registered with another type or help text, or for a duplicate series.

  Counter& counter(std::string_view name, std::string_view help, Labels labels = {});
  Gauge& gauge(std::string_view name, std::string_view help, Labels labels = {});
  /// `bounds_s` are the exported bucket upper bounds in seconds (strictly increasing, > 0);
  /// empty = default_latency_bounds().
  Histogram& histogram(std::string_view name, std::string_view help, Labels labels = {},
                       std::vector<double> bounds_s = {});

  /// A counter whose value is read by `read` at scrape time (it must be monotonic).
  void counter_fn(std::string_view name, std::string_view help, Labels labels,
                  std::function<double()> read);
  /// A gauge whose value is read by `read` at scrape time.
  void gauge_fn(std::string_view name, std::string_view help, Labels labels,
                std::function<double()> read);
  /// Exports an existing LatencyHistogram (e.g. RtThread's TimingStats) at scrape time. The
  /// histogram must outlive the registry's last render().
  void histogram_view(std::string_view name, std::string_view help, Labels labels,
                      const rt::LatencyHistogram& histogram, std::vector<double> bounds_s = {});

  /// Prometheus text exposition (format 0.0.4). Non-RT: allocates.
  [[nodiscard]] std::string render() const;
  void render_to(std::string& out) const;

  /// 1 µs ... 100 ms in 1-2.5-5 steps, in seconds.
  [[nodiscard]] static const std::vector<double>& default_latency_bounds();

  /// Content-Type for the exposition format.
  static constexpr const char* kContentType = "text/plain; version=0.0.4; charset=utf-8";

 private:
  struct Series {
    Labels labels;
    std::unique_ptr<Counter> counter;
    std::unique_ptr<Gauge> gauge;
    std::unique_ptr<Histogram> histogram;
    const rt::LatencyHistogram* histogram_ref{nullptr};
    std::function<double()> read;
    std::vector<double> bounds_s;
  };
  struct Family {
    std::string name;
    std::string help;
    MetricType type{MetricType::kCounter};
    std::vector<Series> series;
  };

  Series& add_series(std::string_view name, std::string_view help, MetricType type, Labels labels);

  mutable std::mutex mutex_;
  std::vector<Family> families_;  // registration order; Series own their metric objects
};

/// Registers the RT loop's own measurements: wake-up latency and loop duration histograms,
/// cycles, overruns, missed periods and post-warm-up page faults. `stats` must outlive
/// `registry`'s last render().
void register_timing_metrics(MetricsRegistry& registry, const rt::TimingStats& stats);

/// Formats a sample value the way Prometheus expects (+Inf, -Inf, NaN, shortest round-trip).
[[nodiscard]] std::string format_value(double value);

}  // namespace rcs::obs
