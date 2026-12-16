// rcs_server: the robot controller server.
//
// M1: runs the real-time loop (SCHED_FIFO, pinned, memory locked, clock_nanosleep TIMER_ABSTIME)
// with an empty controller and reports its timing once per second. Later milestones add the
// fieldbus (M3), API (M4), job pipeline (M5), safety (M6) and metrics (M7).
#include <signal.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>
#include <thread>

#include "rcs/build_info.hpp"
#include "rcs/common/log.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

std::atomic<bool> g_stop{false};  // lock-free, so it may be set from a signal handler

void on_signal(int /*signo*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

void print_version() {
  std::printf("rcs_server %s (%s, %s, sanitizers='%s', alloc_guard=%s)\n",
              rcs::build_info::kVersion, rcs::build_info::kBuildType, rcs::build_info::kCompiler,
              rcs::build_info::kSanitizers, rcs::build_info::kAllocGuard ? "on" : "off");
}

void usage(std::FILE* out) {
  std::fprintf(out,
               "usage: rcs_server [--duration-s S] [--period-us N] [--priority P] [--cpu C]\n"
               "                  [--no-mlock] [--require-rt] [--version] [--help]\n"
               "  --duration-s S   run for S seconds (default 0 = until SIGINT/SIGTERM)\n"
               "  --period-us N    control period in microseconds (default 1000 = 1 kHz)\n"
               "  --priority P     SCHED_FIFO priority 1..99, 0 = SCHED_OTHER (default 80)\n"
               "  --cpu C          pin the RT thread to CPU C, -1 = no pinning (default -1)\n"
               "  --no-mlock       do not mlockall\n"
               "  --require-rt     exit with an error instead of falling back to best-effort\n");
}

void print_status(const rcs::rt::RtThread& rt, const char* prefix) {
  const auto wake = rt.stats().wakeup_latency.snapshot();
  const auto dur = rt.stats().loop_duration.snapshot();
  std::printf(
      "%s cycles=%llu wake_p50_us=%.1f wake_p99_us=%.1f wake_max_us=%.1f loop_max_us=%.1f "
      "overruns=%llu minor_faults=%lld\n",
      prefix, static_cast<unsigned long long>(rt.stats().cycles.load()),
      static_cast<double>(wake.percentile(0.5)) / 1e3,
      static_cast<double>(wake.percentile(0.99)) / 1e3, static_cast<double>(wake.max_ns) / 1e3,
      static_cast<double>(dur.max_ns) / 1e3,
      static_cast<unsigned long long>(rt.stats().overruns.load()),
      static_cast<long long>(rt.stats().minor_faults_after_warmup.load()));
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  rcs::rt::RtConfig config;
  config.name = "rcs_control";
  double duration_s = 0.0;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      auto value = [&]() -> std::string {
        if (i + 1 >= argc) {
          throw std::invalid_argument("missing value for " + arg);
        }
        return argv[++i];
      };
      if (arg == "--version") {
        print_version();
        return 0;
      }
      if (arg == "--help") {
        usage(stdout);
        return 0;
      }
      if (arg == "--duration-s") {
        duration_s = std::stod(value());
      } else if (arg == "--period-us") {
        config.period = std::chrono::microseconds(std::stoll(value()));
      } else if (arg == "--priority") {
        config.priority = std::stoi(value());
      } else if (arg == "--cpu") {
        config.cpu = std::stoi(value());
      } else if (arg == "--no-mlock") {
        config.lock_memory = false;
      } else if (arg == "--require-rt") {
        config.require_rt = true;
      } else {
        throw std::invalid_argument("unknown argument '" + arg + "'");
      }
    }
  } catch (const std::exception& e) {
    rcs::log::error("%s", e.what());
    usage(stderr);
    return 2;
  }

  struct sigaction action {};
  action.sa_handler = &on_signal;
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);

  print_version();
  try {
    // M1 placeholder controller: the cycle body is empty until the fieldbus (M3) and the
    // trajectory stream (M5) exist.
    rcs::rt::RtThread rt(config,
                         [](const rcs::rt::CycleInfo&) { return rcs::rt::CycleResult::kContinue; });
    rt.start();
    const auto start = std::chrono::steady_clock::now();
    auto next_status = start + std::chrono::seconds(1);
    while (!g_stop.load(std::memory_order_relaxed) && rt.running()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      const auto now = std::chrono::steady_clock::now();
      if (duration_s > 0.0 && now - start >= std::chrono::duration<double>(duration_s)) {
        break;
      }
      if (now >= next_status) {
        next_status += std::chrono::seconds(1);
        print_status(rt, "status");
      }
    }
    rt.request_stop();
    rt.join();
    print_status(rt, "final");
  } catch (const std::exception& e) {
    rcs::log::error("%s", e.what());
    return 1;
  }
  return 0;
}
