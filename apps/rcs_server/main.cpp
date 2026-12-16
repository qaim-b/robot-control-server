// rcs_server: the robot controller server.
//
// Runs, in one process:
//   RT thread       ControlCycle at 1 kHz: driver read -> safety state machine, watchdog, overrun
//                   policy -> command -> driver write -> metrics, snapshot, log record
//   driver          FakeDriver (6-joint double integrator); the M3 shared-memory plant
//                   (ShmDriver) is not wired in yet
//   logger thread   drains the binary log ring to --log-file
//   HTTP threads    GET /metrics (Prometheus) and /healthz on --metrics-port
//   main thread     logs state transitions and a status line once per second
//   demo thread     (--demo) a scripted client: jogs, heartbeat loss, EStop/Reset, Stop
// Configuration comes from flags or from --config FILE (one "key = value" per line, the keys
// being the long option names).
//
// TODO(M5): serve the M4 ZeroMQ API (rcs::api::ApiServer, src/api) from this process. The API
// layer is merged and tested, but rcs_server does not start it yet: it needs real
// rcs::api::CommandSink and rcs::api::StateSource implementations (include/rcs/api/backend.hpp),
// which the M5 job pipeline provides. Until then the --demo client below is what drives the
// ControlCycle, and rcs_api_demo serves the API against a StubRobot on its own.
#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "demo_client.hpp"
#include "rcs/build_info.hpp"
#include "rcs/common/log.hpp"
#include "rcs/control/control_cycle.hpp"
#include "rcs/driver/fake_driver.hpp"
#include "rcs/obs/binary_logger.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/obs/metrics_http.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

std::atomic<bool> g_stop{false};  // lock-free, so it may be set from a signal handler

void on_signal(int /*signo*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

struct Options {
  rcs::rt::RtConfig rt;
  double duration_s{0.0};
  std::string driver{"fake"};
  std::string metrics_host{"0.0.0.0"};
  int metrics_port{9100};
  std::string log_file;
  std::string ready_file;
  double heartbeat_timeout_ms{100.0};
  std::uint32_t overrun_limit{5};
  bool demo{false};
  double demo_speed{0.6};
  bool quiet{false};
};

void print_version() {
  std::printf("rcs_server %s (%s, %s, sanitizers='%s', alloc_guard=%s)\n",
              rcs::build_info::kVersion, rcs::build_info::kBuildType, rcs::build_info::kCompiler,
              rcs::build_info::kSanitizers, rcs::build_info::kAllocGuard ? "on" : "off");
  std::fflush(stdout);
}

void usage(std::FILE* out) {
  std::fprintf(
      out,
      "usage: rcs_server [options]\n"
      "  --config FILE            read options from FILE: one 'key = value' per line, keys are\n"
      "                           the long option names below, '#' starts a comment\n"
      "  --duration-s S           run for S seconds (default 0 = until SIGINT/SIGTERM)\n"
      "  --period-us N            control period in microseconds (default 1000 = 1 kHz)\n"
      "  --priority P             SCHED_FIFO priority 1..99, 0 = SCHED_OTHER (default 80)\n"
      "  --cpu C                  pin the RT thread to CPU C, -1 = no pinning (default -1)\n"
      "  --no-mlock               do not mlockall\n"
      "  --require-rt             exit with an error instead of falling back to best-effort\n"
      "  --driver fake            robot driver (only 'fake' so far)\n"
      "  --metrics-host H         address for GET /metrics (default 0.0.0.0)\n"
      "  --metrics-port N         port for GET /metrics; 0 = any free port, -1 = off (9100)\n"
      "  --log-file PATH          write the binary cycle log here (default: off)\n"
      "  --heartbeat-timeout-ms N client heartbeat timeout while moving (default 100)\n"
      "  --overrun-limit N        consecutive RT overruns that fault, 0 = never (default 5)\n"
      "  --demo                   run the built-in demo client (until M5 wires in the API)\n"
      "  --demo-speed F           demo jog speed as a fraction of the limits (default 0.6)\n"
      "  --ready-file PATH        once serving, write 'pid=..' and 'metrics_port=..' here\n"
      "  --quiet                  no status line every second\n"
      "  --version, --help\n");
}

bool truthy(const std::string& v) {
  return v.empty() || v == "1" || v == "true" || v == "yes" || v == "on";
}

std::string trim(const std::string& s) {
  const auto b = s.find_first_not_of(" \t\r");
  if (b == std::string::npos) {
    return {};
  }
  const auto e = s.find_last_not_of(" \t\r");
  return s.substr(b, e - b + 1);
}

bool is_flag(const std::string& key) {
  return key == "no-mlock" || key == "require-rt" || key == "demo" || key == "quiet";
}

/// Turns a config file into the equivalent command-line tokens.
std::vector<std::string> read_config(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::invalid_argument("cannot read config file '" + path + "'");
  }
  std::vector<std::string> tokens;
  std::string line;
  int line_no = 0;
  while (std::getline(in, line)) {
    ++line_no;
    const auto hash = line.find('#');
    if (hash != std::string::npos) {
      line.resize(hash);
    }
    line = trim(line);
    if (line.empty()) {
      continue;
    }
    const auto eq = line.find('=');
    const std::string key = trim(line.substr(0, eq));
    const std::string value = eq == std::string::npos ? "" : trim(line.substr(eq + 1));
    if (key.empty() || key == "config") {
      throw std::invalid_argument(path + ":" + std::to_string(line_no) + ": bad line");
    }
    if (is_flag(key)) {
      if (truthy(value)) {
        tokens.push_back("--" + key);
      }
    } else {
      tokens.push_back("--" + key);
      tokens.push_back(value);
    }
  }
  return tokens;
}

/// Returns nullopt after --help/--version (already handled). Throws std::invalid_argument.
std::optional<Options> parse(int argc, char** argv) {
  std::vector<std::string> args;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config") {
      if (i + 1 >= argc) {
        throw std::invalid_argument("missing value for --config");
      }
      const auto from_file = read_config(argv[++i]);
      args.insert(args.end(), from_file.begin(), from_file.end());
    } else {
      args.push_back(arg);
    }
  }
  Options o;
  o.rt.name = "rcs_control";
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& arg = args[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= args.size()) {
        throw std::invalid_argument("missing value for " + arg);
      }
      return args[++i];
    };
    if (arg == "--version") {
      print_version();
      return std::nullopt;
    }
    if (arg == "--help") {
      usage(stdout);
      return std::nullopt;
    }
    if (arg == "--duration-s") {
      o.duration_s = std::stod(value());
    } else if (arg == "--period-us") {
      o.rt.period = std::chrono::microseconds(std::stoll(value()));
    } else if (arg == "--priority") {
      o.rt.priority = std::stoi(value());
    } else if (arg == "--cpu") {
      o.rt.cpu = std::stoi(value());
    } else if (arg == "--no-mlock") {
      o.rt.lock_memory = false;
    } else if (arg == "--require-rt") {
      o.rt.require_rt = true;
    } else if (arg == "--driver") {
      o.driver = value();
    } else if (arg == "--metrics-host") {
      o.metrics_host = value();
    } else if (arg == "--metrics-port") {
      o.metrics_port = std::stoi(value());
    } else if (arg == "--log-file") {
      o.log_file = value();
    } else if (arg == "--ready-file") {
      o.ready_file = value();
    } else if (arg == "--heartbeat-timeout-ms") {
      o.heartbeat_timeout_ms = std::stod(value());
    } else if (arg == "--overrun-limit") {
      o.overrun_limit = static_cast<std::uint32_t>(std::stoul(value()));
    } else if (arg == "--demo") {
      o.demo = true;
    } else if (arg == "--demo-speed") {
      o.demo_speed = std::stod(value());
    } else if (arg == "--quiet") {
      o.quiet = true;
    } else {
      throw std::invalid_argument("unknown argument '" + arg + "'");
    }
  }
  if (o.driver != "fake") {
    throw std::invalid_argument("--driver: only 'fake' is supported (got '" + o.driver + "')");
  }
  if (!(o.demo_speed > 0.0 && o.demo_speed <= 1.0)) {
    throw std::invalid_argument("--demo-speed must be in (0, 1]");
  }
  if (!(o.heartbeat_timeout_ms > 0.0)) {
    throw std::invalid_argument("--heartbeat-timeout-ms must be > 0");
  }
  return o;
}

void write_ready_file(const std::string& path, int port, const std::string& log_file) {
  const std::string tmp = path + ".tmp";
  {
    std::ofstream out(tmp);
    out << "pid=" << getpid() << "\nmetrics_port=" << port << "\nlog_file=" << log_file << "\n";
  }
  if (std::rename(tmp.c_str(), path.c_str()) != 0) {
    rcs::log::warn("cannot write ready file %s", path.c_str());
  }
}

class TransitionLogger {
 public:
  void drain(rcs::control::ControlCycle& cycle) {
    rcs::control::TransitionRecord r;
    while (cycle.poll_transition(r)) {
      const auto cycle_no = static_cast<unsigned long long>(r.cycle);
      if (r.outcome != rcs::safety::Outcome::kAccepted) {
        rcs::log::info("event %s rejected in %s (%s)", rcs::safety::to_string(r.event),
                       rcs::safety::to_string(r.from), rcs::safety::to_string(r.outcome));
      } else if (r.event == rcs::safety::Event::kFaultDetected) {
        rcs::log::warn("state %s -> %s (%s: %s) at cycle %llu", rcs::safety::to_string(r.from),
                       rcs::safety::to_string(r.to), rcs::safety::to_string(r.event),
                       rcs::control::to_string(r.fault), cycle_no);
      } else {
        rcs::log::info("state %s -> %s (%s) at cycle %llu", rcs::safety::to_string(r.from),
                       rcs::safety::to_string(r.to), rcs::safety::to_string(r.event), cycle_no);
      }
    }
    const auto stop = cycle.last_stop();
    if (stop.sequence != reported_) {
      reported_ = stop.sequence;
      rcs::log::info("stop #%llu (%s, %s): %.1f ms, %.4f rad max joint travel from %.3f rad/s",
                     static_cast<unsigned long long>(stop.sequence),
                     stop.kind == rcs::control::StopKind::kControlled ? "controlled" : "brake",
                     rcs::safety::to_string(stop.cause), stop.duration_s() * 1e3,
                     stop.max_distance_rad(), stop.peak_speed_rad_s());
    }
  }

 private:
  std::uint64_t reported_{0};
};

void print_status(const char* prefix, const rcs::rt::RtThread& rt,
                  const rcs::control::ControlCycle& cycle, const rcs::obs::BinaryLogger* logger,
                  const rcs::obs::MetricsHttpServer* http) {
  const auto wake = rt.stats().wakeup_latency.snapshot();
  const auto dur = rt.stats().loop_duration.snapshot();
  std::printf(
      "%s cycles=%llu state=%s wake_p50_us=%.1f wake_p99_us=%.1f wake_max_us=%.1f "
      "loop_max_us=%.1f overruns=%llu minor_faults=%lld log_written=%llu log_dropped=%llu "
      "scrapes=%llu\n",
      prefix, static_cast<unsigned long long>(rt.stats().cycles.load()),
      rcs::safety::to_string(cycle.state()), static_cast<double>(wake.percentile(0.5)) / 1e3,
      static_cast<double>(wake.percentile(0.99)) / 1e3, static_cast<double>(wake.max_ns) / 1e3,
      static_cast<double>(dur.max_ns) / 1e3,
      static_cast<unsigned long long>(rt.stats().overruns.load()),
      static_cast<long long>(rt.stats().minor_faults_after_warmup.load()),
      static_cast<unsigned long long>(logger != nullptr ? logger->written() : 0),
      static_cast<unsigned long long>(logger != nullptr ? logger->dropped() : 0),
      static_cast<unsigned long long>(http != nullptr ? http->scrapes() : 0));
  std::fflush(stdout);
}

int run(const Options& o) {
  // Destruction runs in reverse: the HTTP server and the RT loop stop before the objects whose
  // metrics they read, and the registry outlives everything registered in it.
  rcs::obs::MetricsRegistry registry;
  rcs::driver::FakeDriverConfig plant;
  plant.clock = rcs::driver::PlantClock::kMonotonic;  // moves in real time, even when late
  plant.dt_s = std::min(static_cast<double>(o.rt.period.count()) * 1e-9, 0.001);
  rcs::driver::FakeDriver driver(plant);

  std::unique_ptr<rcs::obs::BinaryLogger> logger;
  if (!o.log_file.empty()) {
    rcs::obs::BinaryLoggerConfig log_config;
    log_config.period_ns = o.rt.period.count();
    logger = std::make_unique<rcs::obs::BinaryLogger>(log_config);
  }

  rcs::control::ControlConfig control;
  control.heartbeat_timeout_ns = static_cast<std::int64_t>(o.heartbeat_timeout_ms * 1e6);
  control.overrun_fault_limit = o.overrun_limit;
  rcs::control::ControlCycle cycle(control, driver, registry, logger.get());
  rcs::rt::RtThread rt(o.rt,
                       [&cycle](const rcs::rt::CycleInfo& info) { return cycle.step(info); });

  rcs::obs::register_timing_metrics(registry, rt.stats());
  registry
      .gauge("rcs_build_info", "Build of the running server (value is always 1).",
             {{"version", rcs::build_info::kVersion},
              {"build_type", rcs::build_info::kBuildType},
              {"compiler", rcs::build_info::kCompiler},
              {"sanitizers", rcs::build_info::kSanitizers},
              {"driver", o.driver}})
      .set(1.0);
  if (logger) {
    logger->register_metrics(registry);
    // The enum names plus the run's settings, so replay_log.py can draw the limits.
    std::string metadata = rcs::control::log_metadata();
    metadata += "app=rcs_server " + std::string(rcs::build_info::kVersion) + " (" +
                rcs::build_info::kBuildType + ")\n";
    metadata += "heartbeat_timeout_ns=" + std::to_string(control.heartbeat_timeout_ns) + "\n";
    metadata += "overrun_fault_limit=" + std::to_string(control.overrun_fault_limit) + "\n";
    metadata += "demo=" + std::string(o.demo ? "1" : "0") + "\n";
    logger->start(o.log_file, metadata);
    rcs::log::info("binary log: %s (%zu-byte records, ring of %zu)", o.log_file.c_str(),
                   sizeof(rcs::obs::LogRecord), logger->capacity());
  }

  std::unique_ptr<rcs::obs::MetricsHttpServer> http;
  int port = -1;
  if (o.metrics_port >= 0) {
    http = std::make_unique<rcs::obs::MetricsHttpServer>(registry);
    port = http->start(o.metrics_host, o.metrics_port);
    rcs::log::info("metrics: http://%s:%d/metrics", o.metrics_host.c_str(), port);
  }

  rt.start();
  if (!o.ready_file.empty()) {
    write_ready_file(o.ready_file, port, o.log_file);
  }

  // TODO(M5): start rcs::api::ApiServer here, backed by the job pipeline's CommandSink and a
  // StateSource that reads cycle.snapshot() (seqlock) into an rcs::api::RobotStateSnapshot. The
  // ControlCycle request ring is single-producer, so the API's producer and DemoClient must not
  // run at the same time (make --demo and the API mutually exclusive, or route both through the
  // job thread).
  std::unique_ptr<rcs::app::DemoClient> demo;
  if (o.demo) {
    demo = std::make_unique<rcs::app::DemoClient>(cycle, o.demo_speed);
    demo->start();
  }

  TransitionLogger transitions;
  const auto start = std::chrono::steady_clock::now();
  auto next_status = start + std::chrono::seconds(1);
  while (!g_stop.load(std::memory_order_relaxed) && rt.running()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    transitions.drain(cycle);
    const auto now = std::chrono::steady_clock::now();
    if (o.duration_s > 0.0 && now - start >= std::chrono::duration<double>(o.duration_s)) {
      break;
    }
    if (!o.quiet && now >= next_status) {
      next_status += std::chrono::seconds(1);
      print_status("status", rt, cycle, logger.get(), http.get());
    }
  }

  // Shutdown: the client first (no new requests), then the RT loop, then its consumers.
  if (demo) {
    demo->stop();
  }
  rt.request_stop();
  rt.join();
  transitions.drain(cycle);
  if (logger) {
    logger->stop();
  }
  if (http) {
    http->stop();
  }
  print_status("final", rt, cycle, logger.get(), http.get());
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::optional<Options> options;
  try {
    options = parse(argc, argv);
  } catch (const std::exception& e) {
    rcs::log::error("%s", e.what());
    usage(stderr);
    return 2;
  }
  if (!options) {
    return 0;
  }

  struct sigaction action {};
  action.sa_handler = &on_signal;
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);

  print_version();
  try {
    return run(*options);
  } catch (const std::exception& e) {
    rcs::log::error("%s", e.what());
    return 1;
  }
}
