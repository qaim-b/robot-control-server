// rcs_bench_queues: SpscRing vs a mutex-protected std::queue, same bounded try_push/try_pop API.
//
// Throughput: the producer pushes N 32-byte messages as fast as it can (spinning when full), the
//   consumer pops them (spinning when empty) and checks the sequence. Repeated R times; we report
//   the median and the min/max.
// Latency: the producer sends one message every `spacing` ns, stamped with CLOCK_MONOTONIC just
//   before try_push; the consumer busy-polls and records now - stamp on pop. This is the hand-off
//   latency a lightly loaded queue adds (the RT thread's situation), not queueing delay.
// Both threads are pinned to different physical cores (CPUs 2 and 4 by default; 0/1, 2/3, ...
// are SMT siblings on the test machine).
#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include "bench_env.hpp"
#include "json_writer.hpp"
#include "rcs/lockfree/cache_line.hpp"
#include "rcs/lockfree/spsc_ring.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/timing_stats.hpp"

namespace {

struct Msg {
  std::uint64_t seq{0};
  std::int64_t sent_ns{0};
  std::uint64_t payload[2]{};
};
static_assert(sizeof(Msg) == 32);

/// Baseline: the obvious locked queue with the same bounded, non-blocking interface.
template <typename T>
class MutexQueue {
 public:
  explicit MutexQueue(std::size_t capacity) : capacity_(capacity) {}
  bool try_push(const T& value) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.size() >= capacity_) {
      return false;
    }
    queue_.push(value);
    return true;
  }
  bool try_pop(T& out) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) {
      return false;
    }
    out = queue_.front();
    queue_.pop();
    return true;
  }

 private:
  std::mutex mutex_;
  std::queue<T> queue_;
  std::size_t capacity_;
};

struct Options {
  std::uint64_t items = 20'000'000;
  int runs = 5;
  std::uint64_t latency_msgs = 1'000'000;
  std::int64_t spacing_ns = 2'000;
  std::size_t capacity = 1024;
  int producer_cpu = 2;
  int consumer_cpu = 4;
  std::string out = "-";
};

void pin(int cpu) {
  if (cpu < 0) {
    return;
  }
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(static_cast<std::size_t>(cpu), &set);
  pthread_setaffinity_np(pthread_self(), sizeof set, &set);
}

template <typename Queue>
double throughput_run(const Options& opt, bool& ok) {
  Queue queue(opt.capacity);
  std::atomic<int> ready{0};
  std::atomic<bool> go{false};
  std::chrono::steady_clock::time_point start;
  std::chrono::steady_clock::time_point end;
  bool in_order = true;
  std::thread producer([&] {
    pin(opt.producer_cpu);
    ready.fetch_add(1);
    while (!go.load(std::memory_order_acquire)) {
    }
    Msg msg;
    for (std::uint64_t i = 0; i < opt.items; ++i) {
      msg.seq = i;
      while (!queue.try_push(msg)) {
        rcs::lockfree::cpu_relax();
      }
    }
  });
  std::thread consumer([&] {
    pin(opt.consumer_cpu);
    ready.fetch_add(1);
    while (!go.load(std::memory_order_acquire)) {
    }
    Msg msg;
    for (std::uint64_t i = 0; i < opt.items; ++i) {
      while (!queue.try_pop(msg)) {
        rcs::lockfree::cpu_relax();
      }
      in_order = in_order && msg.seq == i;
    }
    end = std::chrono::steady_clock::now();
  });
  while (ready.load() != 2) {
  }
  start = std::chrono::steady_clock::now();
  go.store(true, std::memory_order_release);
  producer.join();
  consumer.join();
  ok = ok && in_order;
  return static_cast<double>(opt.items) / std::chrono::duration<double>(end - start).count();
}

template <typename Queue>
rcs::rt::HistogramSnapshot latency_run(const Options& opt, bool& ok) {
  Queue queue(opt.capacity);
  rcs::rt::LatencyHistogram hist;  // written by the consumer only
  std::atomic<int> ready{0};
  std::atomic<bool> go{false};
  bool in_order = true;
  std::thread producer([&] {
    pin(opt.producer_cpu);
    ready.fetch_add(1);
    while (!go.load(std::memory_order_acquire)) {
    }
    Msg msg;
    std::int64_t next = rcs::rt::now_ns();
    for (std::uint64_t i = 0; i < opt.latency_msgs; ++i) {
      while (rcs::rt::now_ns() < next) {
      }
      next += opt.spacing_ns;
      msg.seq = i;
      msg.sent_ns = rcs::rt::now_ns();
      while (!queue.try_push(msg)) {
        rcs::lockfree::cpu_relax();
      }
    }
  });
  std::thread consumer([&] {
    pin(opt.consumer_cpu);
    ready.fetch_add(1);
    while (!go.load(std::memory_order_acquire)) {
    }
    Msg msg;
    for (std::uint64_t i = 0; i < opt.latency_msgs; ++i) {
      while (!queue.try_pop(msg)) {
      }
      hist.record(rcs::rt::now_ns() - msg.sent_ns);
      in_order = in_order && msg.seq == i;
    }
  });
  while (ready.load() != 2) {
  }
  go.store(true, std::memory_order_release);
  producer.join();
  consumer.join();
  ok = ok && in_order;
  return hist.snapshot();
}

template <typename Queue>
void run_impl(const Options& opt, const char* name, rcs::bench::JsonWriter& json, bool& ok) {
  std::vector<double> rates;
  for (int r = 0; r < opt.runs; ++r) {
    rates.push_back(throughput_run<Queue>(opt, ok));
    std::fprintf(stderr, "%s: throughput run %d: %.2f M msg/s\n", name, r + 1, rates.back() / 1e6);
  }
  std::vector<double> sorted = rates;
  std::sort(sorted.begin(), sorted.end());
  const rcs::rt::HistogramSnapshot lat = latency_run<Queue>(opt, ok);
  std::fprintf(stderr, "%s: latency p50 %llu ns, p99 %llu ns, p99.9 %llu ns, max %llu ns\n", name,
               static_cast<unsigned long long>(lat.percentile(0.5)),
               static_cast<unsigned long long>(lat.percentile(0.99)),
               static_cast<unsigned long long>(lat.percentile(0.999)),
               static_cast<unsigned long long>(lat.max_ns));

  json.begin_object(name);
  json.begin_object("throughput_msgs_per_s");
  json.field("median", sorted[sorted.size() / 2]);
  json.field("min", sorted.front());
  json.field("max", sorted.back());
  json.begin_array("runs");
  for (const double v : rates) {
    json.row({static_cast<std::uint64_t>(v)});
  }
  json.end_array();
  json.end_object();
  rcs::bench::write_percentiles(json, "latency_ns", lat);
  json.end_object();
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string arg = argv[i];
    const std::string val = argv[i + 1];
    if (arg == "--items") {
      opt.items = static_cast<std::uint64_t>(std::stod(val));
    } else if (arg == "--runs") {
      opt.runs = std::stoi(val);
    } else if (arg == "--latency-msgs") {
      opt.latency_msgs = static_cast<std::uint64_t>(std::stod(val));
    } else if (arg == "--spacing-ns") {
      opt.spacing_ns = std::stoll(val);
    } else if (arg == "--capacity") {
      opt.capacity = std::stoul(val);
    } else if (arg == "--producer-cpu") {
      opt.producer_cpu = std::stoi(val);
    } else if (arg == "--consumer-cpu") {
      opt.consumer_cpu = std::stoi(val);
    } else if (arg == "--out") {
      opt.out = val;
    } else {
      std::fprintf(stderr,
                   "usage: rcs_bench_queues [--items N] [--runs R] [--latency-msgs M] "
                   "[--spacing-ns S] [--capacity C] [--producer-cpu P] [--consumer-cpu Q] "
                   "[--out FILE]\n");
      return 2;
    }
  }

  rcs::bench::JsonWriter json;
  json.field("benchmark", "queue_compare");
  rcs::bench::write_environment(json);
  json.begin_object("config");
  json.field("message_bytes", static_cast<std::uint64_t>(sizeof(Msg)));
  json.field("capacity", static_cast<std::uint64_t>(opt.capacity));
  json.field("throughput_items_per_run", opt.items);
  json.field("throughput_runs", opt.runs);
  json.field("latency_messages", opt.latency_msgs);
  json.field("latency_spacing_ns", opt.spacing_ns);
  json.field("producer_cpu", opt.producer_cpu);
  json.field("consumer_cpu", opt.consumer_cpu);
  json.end_object();
  bool ok = true;
  json.begin_object("results");
  run_impl<rcs::lockfree::SpscRing<Msg>>(opt, "spsc_ring", json, ok);
  run_impl<MutexQueue<Msg>>(opt, "mutex_std_queue", json, ok);
  json.end_object();
  json.field("all_messages_in_order", ok);
  if (!json.write_file(opt.out)) {
    std::fprintf(stderr, "cannot write %s\n", opt.out.c_str());
    return 1;
  }
  return ok ? 0 : 1;
}
