// Records the machine, kernel and build a benchmark ran on, so every saved number carries its
// context (PLAN.md rule 2).
#pragma once

#include <sys/utsname.h>
#include <unistd.h>

#include <ctime>
#include <fstream>
#include <string>

#include "json_writer.hpp"
#include "rcs/build_info.hpp"
#include "rcs/rt/timing_stats.hpp"

namespace rcs::bench {

/// Same fields as `uname -a` (minus the trailing "GNU/Linux").
inline std::string uname_a() {
  utsname u{};
  if (uname(&u) != 0) {
    return "unknown";
  }
  return std::string(u.sysname) + " " + u.nodename + " " + u.release + " " + u.version + " " +
         u.machine;
}

/// True only on a PREEMPT_RT kernel (/sys/kernel/realtime exists and reads 1).
inline bool kernel_is_preempt_rt() {
  std::ifstream f("/sys/kernel/realtime");
  int value = 0;
  return f && (f >> value) && value == 1;
}

inline std::string first_line(const char* path) {
  std::ifstream f(path);
  std::string line;
  std::getline(f, line);
  return line;
}

inline std::string cpu_model() {
  std::ifstream f("/proc/cpuinfo");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("model name", 0) == 0) {
      const auto colon = line.find(':');
      return colon == std::string::npos ? line : line.substr(colon + 2);
    }
  }
  return "unknown";
}

inline std::string utc_timestamp() {
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  gmtime_r(&now, &tm);
  char buf[32];
  std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", &tm);
  return buf;
}

/// Writes "environment" and "build" objects into the current JSON object.
inline void write_environment(JsonWriter& json) {
  json.begin_object("environment");
  json.field("uname_a", uname_a());
  json.field("preempt_rt_kernel", kernel_is_preempt_rt());
  json.field("nproc", static_cast<std::int64_t>(sysconf(_SC_NPROCESSORS_ONLN)));
  json.field("cpu_model", cpu_model());
  json.field("sched_rt_runtime_us", first_line("/proc/sys/kernel/sched_rt_runtime_us"));
  json.field("timestamp_utc_container_clock", utc_timestamp());
  json.end_object();
  json.begin_object("build");
  json.field("version", build_info::kVersion);
  json.field("build_type", build_info::kBuildType);
  json.field("compiler", build_info::kCompiler);
  json.field("sanitizers", build_info::kSanitizers);
  json.field("alloc_guard", build_info::kAllocGuard);
  json.end_object();
}

/// Writes min/percentiles/max/mean of a histogram snapshot as an object named `key`.
inline void write_percentiles(JsonWriter& json, const char* key,
                              const rt::HistogramSnapshot& snap) {
  json.begin_object(key);
  json.field("count", snap.total());
  json.field("min", snap.min_ns);
  json.field("p50", snap.percentile(0.50));
  json.field("p90", snap.percentile(0.90));
  json.field("p99", snap.percentile(0.99));
  json.field("p99_9", snap.percentile(0.999));
  json.field("p99_99", snap.percentile(0.9999));
  json.field("max", snap.max_ns);
  json.field("mean", snap.mean_ns());
  json.end_object();
}

/// Non-empty buckets as [lower_ns, upper_ns_exclusive, count] rows, for plotting.
inline void write_buckets(JsonWriter& json, const char* key, const rt::HistogramSnapshot& snap) {
  json.begin_array(key);
  for (std::size_t i = 0; i < snap.buckets.size(); ++i) {
    if (snap.buckets[i] != 0) {
      json.row({rt::LatencyHistogram::bucket_lower(i), rt::LatencyHistogram::bucket_upper(i),
                snap.buckets[i]});
    }
  }
  json.end_array();
}

}  // namespace rcs::bench
