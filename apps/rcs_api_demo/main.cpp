// rcs_api_demo: the M4 API server running against the StubRobot backend (no RT loop, no plant).
// Used by the Python client tests, rcs_cli demos and the rcs_loadgen benchmark.
//
//   rcs_api_demo [--router EP] [--pub EP] [--rate HZ] [--queue N] [--instant]
//                [--duration SECONDS] [--hwm N] [--task-seconds S]
//
// --task-seconds sets how long the stub takes for a MoveL and for each box of a PickPlace or
// RunJob (default 1 s); the live demo uses a longer one so there is time to press Emergency stop.
//
// Prints the bound endpoints ("ROUTER <ep>" and "PUB <ep>") on stdout once listening, so a
// parent process can bind to port "*" and read the real port. Stops on SIGINT/SIGTERM or after
// --duration, then prints request statistics.
#include <signal.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>

#include "rcs/api/server.hpp"
#include "rcs/api/stub_robot.hpp"

namespace {

[[noreturn]] void usage(const char* argv0) {
  std::fprintf(stderr,
               "usage: %s [--router EP] [--pub EP] [--rate HZ] [--queue N] [--instant]\n"
               "          [--duration SECONDS] [--hwm N] [--task-seconds S]\n"
               "defaults: --router tcp://*:5555 --pub tcp://*:5556 --rate 250 --queue 8\n",
               argv0);
  std::exit(1);
}

}  // namespace

int main(int argc, char** argv) {
  rcs::api::ApiServerConfig cfg;
  rcs::api::StubRobot::Config robot_cfg;
  double duration_s = 0.0;  // 0 = until signalled
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char* {
      if (i + 1 >= argc) usage(argv[0]);
      return argv[++i];
    };
    if (a == "--router") {
      cfg.router_endpoint = next();
    } else if (a == "--pub") {
      cfg.pub_endpoint = next();
    } else if (a == "--rate") {
      cfg.publish_rate_hz = std::atof(next());
    } else if (a == "--queue") {
      robot_cfg.queue_capacity = static_cast<std::size_t>(std::atol(next()));
    } else if (a == "--instant") {
      robot_cfg.instant = true;
    } else if (a == "--duration") {
      duration_s = std::atof(next());
    } else if (a == "--hwm") {
      cfg.pub_sndhwm = std::atoi(next());
    } else if (a == "--task-seconds") {
      robot_cfg.task_seconds = std::atof(next());
      if (!(robot_cfg.task_seconds > 0.0)) usage(argv[0]);
    } else {
      usage(argv[0]);
    }
  }

  // Block the stop signals before any thread exists (ZeroMQ I/O thread, API thread) so they are
  // delivered only to sigtimedwait() below.
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);

  rcs::api::StubRobot robot(robot_cfg);
  rcs::api::ApiServer server(cfg, robot, robot);
  try {
    server.start();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "rcs_api_demo: cannot start: %s\n", e.what());
    return 2;
  }
  std::printf("ROUTER %s\nPUB %s\n", server.router_endpoint().c_str(),
              server.pub_endpoint().c_str());
  std::fflush(stdout);

  timespec start{};
  clock_gettime(CLOCK_MONOTONIC, &start);
  for (;;) {
    timespec wait{0, 200'000'000};
    const int sig = sigtimedwait(&stop_signals, nullptr, &wait);
    if (sig == SIGINT || sig == SIGTERM) break;
    if (duration_s > 0) {
      timespec now{};
      clock_gettime(CLOCK_MONOTONIC, &now);
      const double el = static_cast<double>(now.tv_sec - start.tv_sec) +
                        1e-9 * static_cast<double>(now.tv_nsec - start.tv_nsec);
      if (el >= duration_s) break;
    }
    if (!server.running()) {
      std::fprintf(stderr, "rcs_api_demo: API thread exited\n");
      return 3;
    }
  }
  server.stop();

  const auto st = server.stats();
  std::printf("requests %llu cache_hits %llu published %llu bad_envelopes %llu\n",
              static_cast<unsigned long long>(st.handler.requests),
              static_cast<unsigned long long>(st.handler.cache_hits),
              static_cast<unsigned long long>(st.published),
              static_cast<unsigned long long>(st.bad_envelopes));
  for (std::uint8_t c = 0; c < rcs::api::kNumErrorCodes; ++c) {
    const auto n = st.handler.replies_by_code[c];
    if (n > 0) {
      std::printf("  %-18s %llu\n",
                  std::string(rcs::api::to_string(static_cast<rcs::api::ErrorCode>(c))).c_str(),
                  static_cast<unsigned long long>(n));
    }
  }
  return 0;
}
