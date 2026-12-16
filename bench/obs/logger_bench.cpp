// M7 binary logger benchmark: what the RT side pays per record, how fast the logger thread
// drains to disk, and when records are dropped.
//
//   --mode drain  one producer pushes --records records as fast as it can, retrying when the
//                 ring is full (lossless). Measures the logger's sustained write rate: records/s
//                 and MB/s from the first push until stop() has flushed and closed the file
//                 (page cache, no fsync).
//   --mode rate   an RtThread at --rate-hz pushes one record per cycle with try_log (never
//                 waits: a full ring is a counted drop), for --duration-s. Measures try_log's
//                 cost inside the RT cycle, the deepest the ring got, drops and overruns. This is
//                 the production shape (rcs_server: 1 kHz, one record per cycle).
//   --mode burst  one producer calls try_log --records times back to back, no retry. A producer
//                 far faster than the disk: shows that the ring absorbs a burst up to its
//                 capacity and that the rest are dropped and counted, never blocking.
//
//   rcs_bench_logger --mode rate --rate-hz 1000 --duration-s 30 --dir DIR --out FILE.json
// Options: --ring N (records), --batch N, --poll-ms N, --flush-ms N, --priority, --cpu, --keep.
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>

#include "bench_env.hpp"
#include "json_writer.hpp"
#include "rcs/obs/binary_logger.hpp"
#include "rcs/obs/log_record.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/rt_thread.hpp"
#include "rcs/rt/timing_stats.hpp"

namespace {

using namespace std::chrono_literals;

struct Options {
  std::string mode{"rate"};
  double rate_hz{1000.0};
  double duration_s{10.0};
  std::uint64_t records{500'000};
  std::size_t ring{8192};
  std::size_t batch{512};
  int poll_ms{2};
  int flush_ms{200};
  int priority{80};
  int cpu{-1};
  std::string dir{"/tmp"};
  std::string label;
  std::string out{"-"};
  bool keep{false};
};

Options parse(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc) {
        throw std::invalid_argument("missing value for " + arg);
      }
      return argv[++i];
    };
    if (arg == "--mode") {
      o.mode = value();
    } else if (arg == "--rate-hz") {
      o.rate_hz = std::stod(value());
    } else if (arg == "--duration-s") {
      o.duration_s = std::stod(value());
    } else if (arg == "--records") {
      o.records = std::stoull(value());
    } else if (arg == "--ring") {
      o.ring = std::stoul(value());
    } else if (arg == "--batch") {
      o.batch = std::stoul(value());
    } else if (arg == "--poll-ms") {
      o.poll_ms = std::stoi(value());
    } else if (arg == "--flush-ms") {
      o.flush_ms = std::stoi(value());
    } else if (arg == "--priority") {
      o.priority = std::stoi(value());
    } else if (arg == "--cpu") {
      o.cpu = std::stoi(value());
    } else if (arg == "--dir") {
      o.dir = value();
    } else if (arg == "--label") {
      o.label = value();
    } else if (arg == "--out") {
      o.out = value();
    } else if (arg == "--keep") {
      o.keep = true;
    } else {
      throw std::invalid_argument("unknown option " + arg);
    }
  }
  if (o.mode != "drain" && o.mode != "rate" && o.mode != "burst") {
    throw std::invalid_argument("--mode: drain, rate or burst");
  }
  if (!(o.rate_hz > 0.0) || !(o.duration_s > 0.0)) {
    throw std::invalid_argument("--rate-hz and --duration-s must be > 0");
  }
  return o;
}

rcs::obs::LogRecord make_record(std::uint64_t i) {
  rcs::obs::LogRecord r;
  r.cycle = i;
  r.scheduled_ns = static_cast<std::int64_t>(i) * 1'000'000;
  r.wake_ns = r.scheduled_ns + 50'000;
  r.end_ns = r.wake_ns + 10'000;
  for (std::size_t j = 0; j < rcs::driver::kNumJoints; ++j) {
    r.q[j] = 0.001 * static_cast<double>(i + j);
  }
  return r;
}

struct Result {
  double elapsed_s{0.0};
  std::uint64_t attempts{0};
  std::uint64_t full_retries{0};
  std::size_t max_depth{0};
  rcs::rt::HistogramSnapshot push_ns{};
  bool have_push_hist{false};
  std::uint64_t overruns{0};
  std::uint64_t cycles{0};
  bool sched_fifo{false};
};

}  // namespace

int main(int argc, char** argv) {
  Options o;
  try {
    o = parse(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "rcs_bench_logger: %s\n", e.what());
    return 2;
  }
  rcs::obs::BinaryLoggerConfig config;
  config.ring_capacity = o.ring;
  config.batch_records = o.batch;
  config.poll_interval = std::chrono::milliseconds(o.poll_ms);
  config.flush_interval = std::chrono::milliseconds(o.flush_ms);
  config.period_ns = static_cast<std::int64_t>(1e9 / o.rate_hz);
  const std::string path =
      o.dir + "/rcs_bench_logger_" + std::to_string(static_cast<long>(getpid())) + ".rcslog";

  rcs::obs::BinaryLogger logger(config);
  Result res;
  try {
    logger.start(path, "bench=rcs_bench_logger\n");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "rcs_bench_logger: %s\n", e.what());
    return 1;
  }

  const std::int64_t t0 = rcs::rt::now_ns();
  if (o.mode == "drain") {
    for (std::uint64_t i = 0; i < o.records; ++i) {
      const auto rec = make_record(i);
      ++res.attempts;
      while (!logger.try_log(rec)) {
        ++res.full_retries;  // counted in logger.dropped() too; retried, so nothing is lost
        std::this_thread::yield();
      }
    }
    logger.stop();
  } else if (o.mode == "burst") {
    for (std::uint64_t i = 0; i < o.records; ++i) {
      ++res.attempts;
      (void)logger.try_log(make_record(i));
      res.max_depth = std::max(res.max_depth, logger.depth());
    }
    logger.stop();
  } else {
    rcs::rt::LatencyHistogram push_hist;
    std::size_t max_depth = 0;
    const auto total = static_cast<std::uint64_t>(o.rate_hz * o.duration_s);
    rcs::rt::RtConfig rt;
    rt.period = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / o.rate_hz));
    rt.priority = o.priority;
    rt.cpu = o.cpu;
    rt.name = "rcs_log_bench";
    rt.warmup_cycles = 0;
    rcs::rt::RtThread thread(rt, [&](const rcs::rt::CycleInfo& info) {
      auto rec = make_record(info.cycle);
      rec.scheduled_ns = info.scheduled_ns;
      rec.wake_ns = info.wake_ns;
      const std::int64_t a = rcs::rt::now_ns();
      (void)logger.try_log(rec);
      const std::int64_t b = rcs::rt::now_ns();
      push_hist.record(b - a);
      const std::size_t depth = logger.depth();
      max_depth = depth > max_depth ? depth : max_depth;
      return info.cycle + 1 >= total ? rcs::rt::CycleResult::kStop
                                     : rcs::rt::CycleResult::kContinue;
    });
    res.sched_fifo = thread.start().sched_fifo;
    thread.join();
    res.cycles = thread.stats().cycles.load();
    res.overruns = thread.stats().overruns.load();
    res.attempts = res.cycles;
    logger.stop();
    res.max_depth = max_depth;
    res.push_ns = push_hist.snapshot();
    res.have_push_hist = true;
  }
  res.elapsed_s = static_cast<double>(rcs::rt::now_ns() - t0) * 1e-9;

  const std::uint64_t written = logger.written();
  const std::uint64_t dropped = o.mode == "drain" ? 0 : logger.dropped();
  const double mb = static_cast<double>(written * sizeof(rcs::obs::LogRecord)) / 1e6;
  std::printf("%s %s: %llu attempts, %llu written, %llu dropped (%.3f %%), %.0f records/s, "
              "%.1f MB/s, max depth %zu of %zu",
              o.mode.c_str(), o.label.c_str(), static_cast<unsigned long long>(res.attempts),
              static_cast<unsigned long long>(written), static_cast<unsigned long long>(dropped),
              res.attempts ? 100.0 * static_cast<double>(dropped) / static_cast<double>(res.attempts)
                           : 0.0,
              static_cast<double>(written) / res.elapsed_s, mb / res.elapsed_s, res.max_depth,
              logger.capacity());
  if (res.have_push_hist) {
    std::printf(", try_log p50 %llu ns p99 %llu ns max %llu ns, overruns %llu",
                static_cast<unsigned long long>(res.push_ns.percentile(0.50)),
                static_cast<unsigned long long>(res.push_ns.percentile(0.99)),
                static_cast<unsigned long long>(res.push_ns.max_ns),
                static_cast<unsigned long long>(res.overruns));
  }
  std::printf("\n");

  rcs::bench::JsonWriter json;
  json.field("benchmark", "rcs_bench_logger");
  json.field("mode", o.mode);
  json.field("label", o.label);
  rcs::bench::write_environment(json);
  json.begin_object("config");
  json.field("record_bytes", static_cast<std::int64_t>(sizeof(rcs::obs::LogRecord)));
  json.field("ring_capacity", static_cast<std::int64_t>(logger.capacity()));
  json.field("batch_records", static_cast<std::int64_t>(o.batch));
  json.field("poll_ms", o.poll_ms);
  json.field("flush_ms", o.flush_ms);
  json.field("rate_hz", o.mode == "rate" ? o.rate_hz : 0.0);
  json.field("duration_s", o.mode == "rate" ? o.duration_s : 0.0);
  json.field("records", static_cast<std::int64_t>(o.mode == "rate" ? 0 : o.records));
  json.field("dir", o.dir);
  json.end_object();
  json.begin_object("result");
  json.field("elapsed_s", res.elapsed_s);
  json.field("attempts", res.attempts);
  json.field("written", written);
  json.field("dropped", dropped);
  json.field("drop_fraction", res.attempts ? static_cast<double>(dropped) /
                                                 static_cast<double>(res.attempts)
                                           : 0.0);
  json.field("full_ring_retries", res.full_retries);
  json.field("bytes_written", logger.bytes_written());
  json.field("write_errors", logger.write_errors());
  json.field("records_per_s", static_cast<double>(written) / res.elapsed_s);
  json.field("mb_per_s", mb / res.elapsed_s);
  json.field("max_depth", static_cast<std::int64_t>(res.max_depth));
  if (res.have_push_hist) {
    json.field("sched_fifo", res.sched_fifo);
    json.field("cycles", res.cycles);
    json.field("overruns", res.overruns);
    json.field("try_log_p50_ns", res.push_ns.percentile(0.50));
    json.field("try_log_p99_ns", res.push_ns.percentile(0.99));
    json.field("try_log_p999_ns", res.push_ns.percentile(0.999));
    json.field("try_log_max_ns", res.push_ns.max_ns);
  }
  json.end_object();
  if (!o.keep) {
    std::remove(path.c_str());
  }
  if (!json.write_file(o.out)) {
    std::fprintf(stderr, "rcs_bench_logger: cannot write %s\n", o.out.c_str());
    return 1;
  }
  // Lossless modes must be lossless; the rate mode reports drops (the caller judges them).
  if (logger.write_errors() != 0 || (o.mode == "drain" && written != o.records)) {
    return 1;
  }
  return 0;
}
