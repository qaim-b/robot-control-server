// rcs_bench_jitter: wake-up latency of the RT loop under a chosen background load.
//
// Scenarios:
//   idle   no extra load (whatever else the machine is doing still runs).
//   cpu    `stress-ng --cpu <nproc> --cpu-method matrixprod`, spawned by this binary: every CPU,
//          including the RT one, is 100 % busy with SCHED_OTHER work.
//   flood  stand-in for an API flood: N client threads do request/reply round trips over TCP
//          loopback to N echo threads, allocating a fresh request and reply buffer every time
//          (syscalls, softirqs, allocator traffic, all at SCHED_OTHER).
// The RT thread runs a small fixed workload each cycle (6x6 matrix-vector products) and records
// wake-up latency = actual wake time - scheduled wake time.
//
// Output: JSON with p50/p90/p99/p99.9/p99.99/max, the histogram, the setup report and `uname -a`.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "bench_env.hpp"
#include "json_writer.hpp"
#include "rcs/common/log.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/rt_thread.hpp"

extern char** environ;

namespace {

using namespace std::chrono_literals;

struct Options {
  std::string scenario = "idle";
  double duration_s = 60.0;
  std::int64_t period_us = 1000;
  int priority = 80;
  int cpu = 2;
  std::uint64_t warmup_cycles = 1000;
  int flood_pairs = 4;
  int stress_workers = 0;  // 0 = one per online CPU
  int work_iters = 20;
  std::string out = "-";
};

[[noreturn]] void usage(int code) {
  std::fprintf(code == 0 ? stdout : stderr,
               "usage: rcs_bench_jitter [--scenario idle|cpu|flood] [--duration-s S]\n"
               "         [--period-us N] [--priority P] [--cpu C] [--warmup-cycles N]\n"
               "         [--flood-pairs N] [--stress-workers N] [--work-iters N] [--out FILE]\n");
  std::exit(code);
}

Options parse(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        usage(2);
      }
      return argv[++i];
    };
    if (arg == "--scenario") {
      o.scenario = next();
    } else if (arg == "--duration-s") {
      o.duration_s = std::stod(next());
    } else if (arg == "--period-us") {
      o.period_us = std::stoll(next());
    } else if (arg == "--priority") {
      o.priority = std::stoi(next());
    } else if (arg == "--cpu") {
      o.cpu = std::stoi(next());
    } else if (arg == "--warmup-cycles") {
      o.warmup_cycles = std::stoull(next());
    } else if (arg == "--flood-pairs") {
      o.flood_pairs = std::stoi(next());
    } else if (arg == "--stress-workers") {
      o.stress_workers = std::stoi(next());
    } else if (arg == "--work-iters") {
      o.work_iters = std::stoi(next());
    } else if (arg == "--out") {
      o.out = next();
    } else if (arg == "--help") {
      usage(0);
    } else {
      usage(2);
    }
  }
  if (o.scenario != "idle" && o.scenario != "cpu" && o.scenario != "flood") {
    usage(2);
  }
  return o;
}

// ---------------------------------------------------------------------------------------------
// Loads
// ---------------------------------------------------------------------------------------------

class StressNg {
 public:
  StressNg(int workers, double seconds) {
    args_ = {"stress-ng",
             "--cpu",
             std::to_string(workers),
             "--cpu-method",
             "matrixprod",
             "--timeout",
             std::to_string(static_cast<int>(std::ceil(seconds))) + "s",
             "--quiet"};
    std::vector<char*> argv;
    for (auto& a : args_) {
      argv.push_back(a.data());
    }
    argv.push_back(nullptr);
    const int rc = posix_spawnp(&pid_, "stress-ng", nullptr, nullptr, argv.data(), environ);
    if (rc != 0) {
      throw std::runtime_error("cannot start stress-ng: " + std::string(std::strerror(rc)));
    }
  }
  ~StressNg() { stop(); }
  StressNg(const StressNg&) = delete;
  StressNg& operator=(const StressNg&) = delete;

  void stop() {
    if (pid_ > 0) {
      kill(pid_, SIGTERM);
      int status = 0;
      waitpid(pid_, &status, 0);
      pid_ = -1;
    }
  }
  [[nodiscard]] std::string command() const {
    std::string cmd;
    for (const auto& a : args_) {
      cmd += (cmd.empty() ? "" : " ") + a;
    }
    return cmd;
  }

 private:
  std::vector<std::string> args_;
  pid_t pid_{-1};
};

bool send_all(int fd, const char* data, std::size_t len) {
  while (len > 0) {
    const ssize_t n = send(fd, data, len, MSG_NOSIGNAL);
    if (n <= 0) {
      return false;
    }
    data += n;
    len -= static_cast<std::size_t>(n);
  }
  return true;
}

bool recv_all(int fd, char* data, std::size_t len) {
  while (len > 0) {
    const ssize_t n = recv(fd, data, len, 0);
    if (n <= 0) {
      return false;
    }
    data += n;
    len -= static_cast<std::size_t>(n);
  }
  return true;
}

class TcpFlood {
 public:
  explicit TcpFlood(int pairs) {
    try {
      connect_pairs(pairs);
    } catch (...) {
      stop();
      throw;
    }
  }

  void connect_pairs(int pairs) {
    listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    socklen_t len = sizeof addr;
    if (listen_fd_ < 0 || bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0 ||
        listen(listen_fd_, pairs) != 0 ||
        getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) != 0) {
      throw std::runtime_error("TcpFlood: cannot listen on loopback");
    }
    for (int i = 0; i < pairs; ++i) {
      const int client = socket(AF_INET, SOCK_STREAM, 0);
      if (client < 0 || connect(client, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) {
        throw std::runtime_error("TcpFlood: connect failed");
      }
      const int server = accept(listen_fd_, nullptr, nullptr);
      if (server < 0) {
        throw std::runtime_error("TcpFlood: accept failed");
      }
      const int one = 1;
      setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
      setsockopt(server, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
      threads_.emplace_back([server] { echo(server); });
      threads_.emplace_back([this, client, i] { request_loop(client, static_cast<unsigned>(i)); });
    }
  }
  ~TcpFlood() { stop(); }
  TcpFlood(const TcpFlood&) = delete;
  TcpFlood& operator=(const TcpFlood&) = delete;

  void stop() {
    stop_.store(true);
    for (auto& t : threads_) {
      if (t.joinable()) {
        t.join();
      }
    }
    if (listen_fd_ >= 0) {
      close(listen_fd_);
      listen_fd_ = -1;
    }
  }
  [[nodiscard]] std::uint64_t round_trips() const { return round_trips_.load(); }

 private:
  static void echo(int fd) {
    std::vector<char> buf(4096);
    while (true) {
      const ssize_t n = recv(fd, buf.data(), buf.size(), 0);
      if (n <= 0 || !send_all(fd, buf.data(), static_cast<std::size_t>(n))) {
        break;
      }
    }
    close(fd);
  }

  void request_loop(int fd, unsigned seed) {
    std::mt19937 rng(seed);
    while (!stop_.load(std::memory_order_relaxed)) {
      const std::size_t size = 64 + rng() % 960;
      std::string request(size, static_cast<char>('a' + seed % 26));  // new buffer per request
      std::vector<char> reply(size);
      if (!send_all(fd, request.data(), request.size()) ||
          !recv_all(fd, reply.data(), reply.size())) {
        break;
      }
      round_trips_.fetch_add(1, std::memory_order_relaxed);
    }
    shutdown(fd, SHUT_RDWR);
    close(fd);
  }

  int listen_fd_{-1};
  std::vector<std::thread> threads_;
  std::atomic<bool> stop_{false};
  std::atomic<std::uint64_t> round_trips_{0};
};

// ---------------------------------------------------------------------------------------------
// RT workload: a few 6x6 matrix-vector products, the size of a 6-DoF arm's dynamics terms.
// ---------------------------------------------------------------------------------------------
struct Workload {
  std::array<double, 36> m{};
  std::array<double, 6> x{1.0, 0.5, -0.25, 0.125, 2.0, -1.0};
  int iters{20};

  Workload() {
    for (std::size_t i = 0; i < m.size(); ++i) {
      m[i] = std::sin(static_cast<double>(i)) * 0.5;
    }
  }
  double step() noexcept {
    double norm = 0.0;
    for (int k = 0; k < iters; ++k) {
      std::array<double, 6> y{};
      for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 6; ++c) {
          y[r] += m[r * 6 + c] * x[c];
        }
      }
      norm = 1e-9;
      for (const double v : y) {
        norm = std::max(norm, std::fabs(v));
      }
      for (std::size_t r = 0; r < 6; ++r) {
        x[r] = y[r] / norm + 0.01;
      }
    }
    return norm;
  }
};

}  // namespace

int main(int argc, char** argv) {
  const Options opt = parse(argc, argv);
  const auto nproc = static_cast<int>(sysconf(_SC_NPROCESSORS_ONLN));
  const auto measured_cycles = static_cast<std::uint64_t>(
      std::llround(opt.duration_s * 1e6 / static_cast<double>(opt.period_us)));
  const double total_s =
      opt.duration_s +
      static_cast<double>(opt.warmup_cycles * static_cast<std::uint64_t>(opt.period_us)) / 1e6;

  const std::string loadavg_start = rcs::bench::first_line("/proc/loadavg");
  std::unique_ptr<StressNg> stress;
  std::unique_ptr<TcpFlood> flood;
  if (opt.scenario == "cpu") {
    stress = std::make_unique<StressNg>(opt.stress_workers > 0 ? opt.stress_workers : nproc,
                                        total_s + 5.0);
    std::this_thread::sleep_for(1s);  // let the workers ramp up
  } else if (opt.scenario == "flood") {
    flood = std::make_unique<TcpFlood>(opt.flood_pairs);
    std::this_thread::sleep_for(500ms);
  }

  rcs::rt::RtConfig config;
  config.period = std::chrono::microseconds(opt.period_us);
  config.priority = opt.priority;
  config.cpu = opt.cpu;
  config.warmup_cycles = opt.warmup_cycles;
  config.max_cycles = opt.warmup_cycles + measured_cycles;
  config.name = "rcs_jitter";

  Workload work;
  work.iters = opt.work_iters;
  std::atomic<double> sink{0.0};
  rcs::rt::RtThread rt(config, [&](const rcs::rt::CycleInfo&) {
    sink.store(work.step(), std::memory_order_relaxed);
    return rcs::rt::CycleResult::kContinue;
  });

  const std::uint64_t flood_before = flood ? flood->round_trips() : 0;
  const auto t0 = std::chrono::steady_clock::now();
  const rcs::rt::RtSetupReport report = rt.start();
  auto next_progress = t0 + 10s;
  while (rt.running()) {
    std::this_thread::sleep_for(100ms);
    if (std::chrono::steady_clock::now() >= next_progress) {
      next_progress += 10s;
      const auto snap = rt.stats().wakeup_latency.snapshot();
      rcs::log::info("jitter[%s]: %llu cycles, p99 %llu ns, max %llu ns", opt.scenario.c_str(),
                     static_cast<unsigned long long>(rt.stats().cycles.load()),
                     static_cast<unsigned long long>(snap.percentile(0.99)),
                     static_cast<unsigned long long>(snap.max_ns));
    }
  }
  rt.join();
  const double elapsed_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const std::uint64_t flood_trips = flood ? flood->round_trips() - flood_before : 0;
  const std::string stress_cmd = stress ? stress->command() : "";
  if (stress) {
    stress->stop();
  }
  if (flood) {
    flood->stop();
  }
  const std::string loadavg_end = rcs::bench::first_line("/proc/loadavg");

  const auto& stats = rt.stats();
  const rcs::rt::HistogramSnapshot wake = stats.wakeup_latency.snapshot();
  const rcs::rt::HistogramSnapshot dur = stats.loop_duration.snapshot();

  rcs::bench::JsonWriter json;
  json.field("benchmark", "jitter");
  json.field("scenario", opt.scenario);
  json.field("kernel_note", rcs::bench::kernel_is_preempt_rt()
                                ? "PREEMPT_RT kernel"
                                : "NOT a real-time kernel: numbers are best-effort, not RT");
  rcs::bench::write_environment(json);
  json.begin_object("config");
  json.field("period_ns", static_cast<std::int64_t>(config.period.count()));
  json.field("priority", opt.priority);
  json.field("cpu", opt.cpu);
  json.field("duration_s", opt.duration_s);
  json.field("warmup_cycles", opt.warmup_cycles);
  json.field("work_iters", opt.work_iters);
  json.end_object();
  json.begin_object("setup");
  json.field("sched_fifo", report.sched_fifo);
  json.field("priority", report.priority);
  json.field("pinned", report.pinned);
  json.field("cpu", report.cpu);
  json.field("memory_locked", report.memory_locked);
  json.field("stack_prefaulted_bytes", static_cast<std::uint64_t>(report.stack_prefaulted_bytes));
  json.field("alloc_guard_armed", report.alloc_guard_armed);
  json.end_object();
  json.begin_object("load");
  if (opt.scenario == "cpu") {
    json.field("type", "stress-ng");
    json.field("command", stress_cmd);
  } else if (opt.scenario == "flood") {
    json.field("type", "tcp_loopback_request_reply");
    json.field("pairs", opt.flood_pairs);
    json.field("round_trips", flood_trips);
    json.field("round_trips_per_s", static_cast<double>(flood_trips) / elapsed_s);
  } else {
    json.field("type", "none");
  }
  json.field("loadavg_start", loadavg_start);
  json.field("loadavg_end", loadavg_end);
  json.end_object();
  json.begin_object("results");
  json.field("elapsed_s", elapsed_s);
  json.field("cycles", stats.cycles.load());
  json.field("overruns", stats.overruns.load());
  json.field("missed_periods", stats.missed_periods.load());
  json.field("minor_faults_after_warmup", stats.minor_faults_after_warmup.load());
  json.field("major_faults_after_warmup", stats.major_faults_after_warmup.load());
  rcs::bench::write_percentiles(json, "wakeup_latency_ns", wake);
  rcs::bench::write_percentiles(json, "loop_duration_ns", dur);
  json.end_object();
  rcs::bench::write_buckets(json, "wakeup_latency_buckets", wake);
  if (!json.write_file(opt.out)) {
    rcs::log::error("cannot write %s", opt.out.c_str());
    return 1;
  }
  std::fprintf(stderr,
               "jitter[%s]: %llu samples  p50 %.1f us  p99 %.1f us  p99.9 %.1f us  max %.1f us  "
               "overruns %llu  faults %lld/%lld\n",
               opt.scenario.c_str(), static_cast<unsigned long long>(wake.total()),
               static_cast<double>(wake.percentile(0.5)) / 1e3,
               static_cast<double>(wake.percentile(0.99)) / 1e3,
               static_cast<double>(wake.percentile(0.999)) / 1e3,
               static_cast<double>(wake.max_ns) / 1e3,
               static_cast<unsigned long long>(stats.overruns.load()),
               static_cast<long long>(stats.minor_faults_after_warmup.load()),
               static_cast<long long>(stats.major_faults_after_warmup.load()));
  return 0;
}
