// rcs_server: the robot controller server.
//
// Runs, in one process:
//   RT thread       ControlCycle at 1 kHz: driver read -> safety state machine, watchdog, overrun
//                   policy -> job stream -> command (computed torque while a job moves the arm)
//                   -> driver write -> metrics, snapshot, log record
//   driver          --driver shm: the MuJoCo kitchen in rcs_plant over the shared-memory
//                   fieldbus (M3, ShmDriver); --driver fake: FakeDriver (6-joint double
//                   integrator, no items)
//   API thread      the ZeroMQ API (M4): ROUTER requests, PUB state stream (ServerBackend)
//   planner thread  the job pipeline (M5, JobPlanner; needs arm-motion-control): plans jobs with
//                   amc, times them with TOPP-RA and streams 1 kHz samples to the RT thread
//   logger thread   drains the binary log ring to --log-file
//   HTTP threads    GET /metrics (Prometheus) and /healthz on --metrics-port
//   main thread     logs state transitions and a status line once per second
//   demo thread     (--demo, instead of the API) a scripted client: jogs, heartbeat loss,
//                   EStop/Reset, Stop
// Configuration comes from flags or from --config FILE (one "key = value" per line, the keys
// being the long option names).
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
#include "rcs/api/server.hpp"
#include "rcs/build_info.hpp"
#include "rcs/common/log.hpp"
#include "rcs/control/control_cycle.hpp"
#include "rcs/driver/fake_driver.hpp"
#include "rcs/fieldbus/shm_driver.hpp"
#include "rcs/jobs/server_backend.hpp"
#include "rcs/obs/binary_logger.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/obs/metrics_http.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/rt_thread.hpp"
#if RCS_SERVER_WITH_JOBS
#include "rcs/jobs/computed_torque_tracker.hpp"
#include "rcs/jobs/job_planner.hpp"
#endif

namespace {

std::atomic<bool> g_stop{false};  // lock-free, so it may be set from a signal handler

void on_signal(int /*signo*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

struct Options {
  rcs::rt::RtConfig rt;
  double duration_s{0.0};
  std::string driver{"fake"};
  std::string shm_name{"/rcs_fieldbus"};
  double plant_wait_s{60.0};
  std::uint32_t stale_tolerance{1};
  // Kitchen and job pipeline (M5).
  std::uint64_t seed{0};
  int items{8};
  std::string kitchen;
  bool pipeline{true};
  std::string job_report;
  std::size_t stream_chunks{128};
  // API (M4): empty router = no API.
  std::string api_router{"tcp://*:5555"};
  std::string api_pub{"tcp://*:5556"};
  double publish_hz{250.0};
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
      "  --driver fake|shm        robot driver: the FakeDriver, or the MuJoCo plant (rcs_plant)\n"
      "                           over the shared-memory fieldbus (default fake)\n"
      "  --shm NAME               fieldbus process image (default /rcs_fieldbus)\n"
      "  --plant-wait-s S         --driver shm: wait this long for the plant (default 60)\n"
      "  --stale-tolerance N      --driver shm: stale plant cycles bridged before plant_lost\n"
      "                           (default 1: a dead plant faults within 3 cycles; a VM that\n"
      "                           stalls the plant needs more, see docs/notes/M3-fieldbus.md)\n"
      "  --seed S                 kitchen seed; must match the plant's --seed (default 0)\n"
      "  --items N                grocery items; must match the plant's --boxes (default 8)\n"
      "  --kitchen FILE           a fixed kitchen (amc kitchen file, or 'standard'); must match\n"
      "                           the plant's --kitchen. Jobs then fetch items from the shelves\n"
      "                           to the counter; --seed and --items are ignored\n"
      "  --no-pipeline            prepare each motion only after the previous one ended\n"
      "  --job-report PATH        append one JSON line per job (timing, gaps, item poses)\n"
      "  --stream-chunks N        trajectory pool, chunks of 128 ms (power of two, default 128)\n"
      "  --api-router EP          ZeroMQ ROUTER endpoint (default tcp://*:5555; '' = no API)\n"
      "  --api-pub EP             ZeroMQ PUB endpoint of the state stream (default tcp://*:5556)\n"
      "  --publish-hz F           state stream rate (default 250)\n"
      "  --metrics-host H         address for GET /metrics (default 0.0.0.0)\n"
      "  --metrics-port N         port for GET /metrics; 0 = any free port, -1 = off (9100)\n"
      "  --log-file PATH          write the binary cycle log here (default: off)\n"
      "  --heartbeat-timeout-ms N client heartbeat timeout while moving (default 100)\n"
      "  --overrun-limit N        consecutive RT overruns that fault, 0 = never (default 5)\n"
      "  --demo                   run the built-in demo client instead of the API (jogs)\n"
      "  --demo-speed F           demo jog speed as a fraction of the limits (default 0.6)\n"
      "  --ready-file PATH        once serving, write 'pid=..', 'metrics_port=..', the API\n"
      "                           endpoints and the kitchen's items and pick order here\n"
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
  return key == "no-mlock" || key == "require-rt" || key == "demo" || key == "quiet" ||
         key == "no-pipeline";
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
    } else if (arg == "--shm") {
      o.shm_name = value();
    } else if (arg == "--plant-wait-s") {
      o.plant_wait_s = std::stod(value());
    } else if (arg == "--stale-tolerance") {
      o.stale_tolerance = static_cast<std::uint32_t>(std::stoul(value()));
    } else if (arg == "--seed") {
      o.seed = std::stoull(value());
    } else if (arg == "--items") {
      o.items = std::stoi(value());
    } else if (arg == "--kitchen") {
      o.kitchen = value();
    } else if (arg == "--no-pipeline") {
      o.pipeline = false;
    } else if (arg == "--job-report") {
      o.job_report = value();
    } else if (arg == "--stream-chunks") {
      o.stream_chunks = static_cast<std::size_t>(std::stoul(value()));
    } else if (arg == "--api-router") {
      o.api_router = value();
    } else if (arg == "--api-pub") {
      o.api_pub = value();
    } else if (arg == "--publish-hz") {
      o.publish_hz = std::stod(value());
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
  if (o.driver != "fake" && o.driver != "shm") {
    throw std::invalid_argument("--driver must be 'fake' or 'shm' (got '" + o.driver + "')");
  }
  if (o.demo) {
    o.api_router.clear();  // the demo client is the request ring's only producer
  }
  if (o.items < 1 || o.items > 16) {
    throw std::invalid_argument("--items must be 1..16");
  }
  if (!(o.demo_speed > 0.0 && o.demo_speed <= 1.0)) {
    throw std::invalid_argument("--demo-speed must be in (0, 1]");
  }
  if (!(o.heartbeat_timeout_ms > 0.0)) {
    throw std::invalid_argument("--heartbeat-timeout-ms must be > 0");
  }
  return o;
}

void write_ready_file(const std::string& path, int port, const std::string& log_file,
                      const std::string& extra) {
  const std::string tmp = path + ".tmp";
  {
    std::ofstream out(tmp);
    out << "pid=" << getpid() << "\nmetrics_port=" << port << "\nlog_file=" << log_file << "\n"
        << extra;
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
      "loop_p50_us=%.1f loop_p99_us=%.1f loop_max_us=%.1f overruns=%llu missed_periods=%llu "
      "minor_faults=%lld log_written=%llu log_dropped=%llu scrapes=%llu\n",
      prefix, static_cast<unsigned long long>(rt.stats().cycles.load()),
      rcs::safety::to_string(cycle.state()), static_cast<double>(wake.percentile(0.5)) / 1e3,
      static_cast<double>(wake.percentile(0.99)) / 1e3, static_cast<double>(wake.max_ns) / 1e3,
      static_cast<double>(dur.percentile(0.5)) / 1e3,
      static_cast<double>(dur.percentile(0.99)) / 1e3, static_cast<double>(dur.max_ns) / 1e3,
      static_cast<unsigned long long>(rt.stats().overruns.load()),
      static_cast<unsigned long long>(rt.stats().missed_periods.load()),
      static_cast<long long>(rt.stats().minor_faults_after_warmup.load()),
      static_cast<unsigned long long>(logger != nullptr ? logger->written() : 0),
      static_cast<unsigned long long>(logger != nullptr ? logger->dropped() : 0),
      static_cast<unsigned long long>(http != nullptr ? http->scrapes() : 0));
  std::fflush(stdout);
}

/// --driver shm: the link counters, so a run's log shows how often the VM stalled the plant.
void print_link(const char* prefix, const rcs::fieldbus::ShmDriver* shm) {
  if (shm == nullptr) {
    return;
  }
  const rcs::fieldbus::ShmLinkStats s = shm->link_stats();
  std::printf(
      "%s_link fresh=%llu missed=%llu bridged=%llu plant_lost=%llu device_fault_reads=%llu "
      "checksum_errors=%llu max_stale_streak=%u streaks_1_to_8plus=%llu,%llu,%llu,%llu,%llu,%llu,"
      "%llu,%llu\n",
      prefix, static_cast<unsigned long long>(s.fresh_samples),
      static_cast<unsigned long long>(s.missed_cycles),
      static_cast<unsigned long long>(s.bridged_cycles),
      static_cast<unsigned long long>(s.plant_lost_events),
      static_cast<unsigned long long>(s.device_fault_reads),
      static_cast<unsigned long long>(s.checksum_errors), s.max_stale_streak,
      static_cast<unsigned long long>(s.stale_streaks[0]),
      static_cast<unsigned long long>(s.stale_streaks[1]),
      static_cast<unsigned long long>(s.stale_streaks[2]),
      static_cast<unsigned long long>(s.stale_streaks[3]),
      static_cast<unsigned long long>(s.stale_streaks[4]),
      static_cast<unsigned long long>(s.stale_streaks[5]),
      static_cast<unsigned long long>(s.stale_streaks[6]),
      static_cast<unsigned long long>(s.stale_streaks[7]));
  std::fflush(stdout);
}

std::string join(const std::vector<std::string>& v, const char* sep = ",") {
  std::string out;
  for (std::size_t i = 0; i < v.size(); ++i) {
    out += (i == 0 ? "" : sep) + v[i];
  }
  return out;
}

int run(const Options& o) {
  // Destruction runs in reverse: the API, the planner, the HTTP server and the RT loop stop
  // before the objects they use, and the registry outlives everything registered in it.
  rcs::obs::MetricsRegistry registry;

  // --- the driver ------------------------------------------------------------------------------
  std::unique_ptr<rcs::driver::RobotDriver> driver;
  rcs::fieldbus::ShmDriver* shm = nullptr;
  if (o.driver == "shm") {
    rcs::fieldbus::ShmDriverConfig dc;
    dc.shm_name = o.shm_name;
    dc.attach_timeout = std::chrono::milliseconds(static_cast<long long>(o.plant_wait_s * 1e3));
    dc.stale_tolerance = o.stale_tolerance;
    rcs::log::info("waiting up to %.0f s for the plant (%s), stale tolerance %u cycles",
                   o.plant_wait_s, o.shm_name.c_str(), o.stale_tolerance);
    auto d = std::make_unique<rcs::fieldbus::ShmDriver>(dc);
    shm = d.get();
    driver = std::move(d);
  } else {
    rcs::driver::FakeDriverConfig plant;
    plant.clock = rcs::driver::PlantClock::kMonotonic;  // moves in real time, even when late
    plant.dt_s = std::min(static_cast<double>(o.rt.period.count()) * 1e-9, 0.001);
#if RCS_SERVER_WITH_JOBS
    if (!o.api_router.empty()) {
      plant.q0 = rcs::jobs::kitchen_home();  // where the planner's kitchen starts
    }
#endif
    driver = std::make_unique<rcs::driver::FakeDriver>(plant);
  }
  rcs::jobs::ServerBackend::SceneReader scene_reader;
  if (shm != nullptr) {
    scene_reader = [shm](rcs::fieldbus::SceneMsg& out) { return shm->read_scene(out); };
  }

  std::unique_ptr<rcs::obs::BinaryLogger> logger;
  if (!o.log_file.empty()) {
    rcs::obs::BinaryLoggerConfig log_config;
    log_config.period_ns = o.rt.period.count();
    logger = std::make_unique<rcs::obs::BinaryLogger>(log_config);
  }

  const bool api = !o.api_router.empty();
  rcs::control::ControlConfig control;
  control.heartbeat_timeout_ns = static_cast<std::int64_t>(o.heartbeat_timeout_ms * 1e6);
  control.overrun_fault_limit = o.overrun_limit;
#if RCS_SERVER_WITH_JOBS
  const bool jobs = api;
#else
  const bool jobs = false;
#endif
  control.stream_chunks = jobs ? o.stream_chunks : 0;
  rcs::control::ControlCycle cycle(control, *driver, registry, logger.get());
  rcs::rt::RtThread rt(o.rt, [&cycle](const rcs::rt::CycleInfo& info) { return cycle.step(info); });

  // --- the job pipeline (M5) -------------------------------------------------------------------
  std::string ready_extra;
  int num_items = o.items;  // a fixed kitchen (--kitchen) has its own count
#if RCS_SERVER_WITH_JOBS
  std::unique_ptr<rcs::jobs::JobPlanner> planner;
  std::unique_ptr<rcs::jobs::ComputedTorqueTracker> tracker;
  if (jobs) {
    rcs::jobs::PlannerConfig pc;
    pc.seed = o.seed;
    pc.items = o.items;
    pc.kitchen = o.kitchen;
    pc.pipelined = o.pipeline;
    pc.report_path = o.job_report;
    pc.overruns = [&rt] { return rt.stats().overruns.load(); };
    planner = std::make_unique<rcs::jobs::JobPlanner>(pc, cycle, scene_reader);
    num_items = planner->num_items();
    if (shm != nullptr) {
      // The plant must run the same kitchen.
      rcs::fieldbus::SceneMsg scene{};
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (!shm->read_scene(scene) && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (scene.session == 0) {
        throw std::runtime_error("the plant publishes no scene (an rcs_plant older than M5?)");
      }
      if (const std::string why = planner->check_scene(scene); !why.empty()) {
        throw std::runtime_error("plant kitchen mismatch: " + why);
      }
      // Computed torque on amc's model of the arm; only on the MuJoCo plant (the FakeDriver's
      // joints are plain double integrators, which this model does not describe).
      tracker = std::make_unique<rcs::jobs::ComputedTorqueTracker>(planner->robot());
      cycle.set_tracker(tracker.get());
    }
    std::vector<std::string> order;
    for (const int i : planner->pick_order()) {
      order.push_back(std::to_string(i));
    }
    ready_extra += "items=" + join(planner->item_names()) + "\npick_order=" + join(order) + "\n";
    rcs::log::info("job pipeline: %s, %d items, %s, %zu-chunk stream, %s tracking",
                   o.kitchen.empty() ? ("kitchen seed " + std::to_string(o.seed)).c_str()
                                     : ("fixed kitchen " + o.kitchen).c_str(),
                   num_items, o.pipeline ? "pipelined" : "NOT pipelined", control.stream_chunks,
                   tracker ? "computed-torque" : "velocity");
  }
  rcs::jobs::JobQueue* job_queue = planner.get();
#else
  rcs::jobs::JobQueue* job_queue = nullptr;
  if (api) {
    rcs::log::warn("built without arm-motion-control: the API refuses motion commands");
  }
#endif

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
    metadata += "driver=" + o.driver + "\n";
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
#if RCS_SERVER_WITH_JOBS
  if (planner) {
    planner->start();
  }
#endif

  // --- the API (M4) ----------------------------------------------------------------------------
  rcs::jobs::ServerBackend backend(cycle, job_queue, scene_reader);
  std::unique_ptr<rcs::api::ApiServer> api_server;
  if (api) {
    rcs::api::ApiServerConfig ac;
    ac.router_endpoint = o.api_router;
    ac.pub_endpoint = o.api_pub;
    ac.publish_rate_hz = o.publish_hz;
    ac.handler.limits.num_boxes = static_cast<std::uint32_t>(num_items);
    api_server = std::make_unique<rcs::api::ApiServer>(ac, backend, backend);
    api_server->start();
    rcs::log::info("API: requests %s, state stream %s", api_server->router_endpoint().c_str(),
                   api_server->pub_endpoint().c_str());
    ready_extra +=
        "router=" + api_server->router_endpoint() + "\npub=" + api_server->pub_endpoint() + "\n";
  }
  if (!o.ready_file.empty()) {
    write_ready_file(o.ready_file, port, o.log_file, ready_extra);
  }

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

  // Shutdown: the clients first (no new requests), then the planner, the RT loop, and its
  // consumers.
  if (api_server) {
    api_server->stop();
  }
  if (demo) {
    demo->stop();
  }
#if RCS_SERVER_WITH_JOBS
  if (planner) {
    planner->stop();
  }
#endif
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
  print_link("final", shm);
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
