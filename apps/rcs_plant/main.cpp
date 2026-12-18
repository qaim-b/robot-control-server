// rcs_plant: the simulated robot process on the far side of the shared-memory fieldbus (M3).
//
// Runs arm-motion-control's MuJoCo kitchen (UR5e with suction tool, seeded grocery items on the
// counter, shelves) on its own 1 kHz RtThread. Every cycle it reads the server's command from the
// process image, applies it through the simulated drive (or its safe brake when the server is
// gone) and the suction valve, steps the physics and publishes the measured state and the item
// poses. See rcs/plant/plant.hpp and docs/notes/M3-fieldbus.md.
#include <signal.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <exception>
#include <string>
#include <thread>

#include "rcs/build_info.hpp"
#include "rcs/common/log.hpp"
#include "rcs/plant/plant.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

std::atomic<bool> g_stop{false};  // lock-free: may be set from a signal handler

void on_signal(int /*signo*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

void usage(std::FILE* out) {
  std::fprintf(
      out,
      "usage: rcs_plant [options]\n"
      "  --shm NAME             process image name (default /rcs_fieldbus)\n"
      "  --seed S               scenario seed (default 0)\n"
      "  --boxes N              grocery items on the counter, 0..16 (default 8; 0 = none)\n"
      "  --kitchen FILE         a fixed kitchen instead (amc kitchen file, or 'standard'): its\n"
      "                         items stand on the shelves; --seed and --boxes are ignored\n"
      "  --period-us N          plant cycle period in microseconds (default 1000)\n"
      "  --server-tolerance N   cycles without a fresh command before the brake (default 1)\n"
      "  --priority P           SCHED_FIFO priority, 0 = SCHED_OTHER (default 80)\n"
      "  --cpu C                pin the plant's RT thread to CPU C (default -1 = no pinning)\n"
      "  --no-mlock             do not mlockall\n"
      "  --require-rt           exit instead of falling back to best-effort scheduling\n"
      "  --duration-s S         run S seconds (default 0 = until SIGINT/SIGTERM)\n"
      "  --unlink               remove the shared-memory name on exit\n"
      "  --status-every-s S     status line period, 0 = final line only (default 1)\n"
      "  --stats-out FILE       write the final counters as JSON\n"
      "  --version | --help\n");
}

void print_status(const rcs::plant::Plant& plant, const rcs::rt::RtThread& rt, const char* tag) {
  const rcs::plant::PlantStats s = plant.stats();
  const auto wake = rt.stats().wakeup_latency.snapshot();
  const auto loop = rt.stats().loop_duration.snapshot();
  std::printf(
      "%s cycles=%llu sim_time_s=%.3f server=%s braking=%d brakes=%llu fresh_cmds=%llu "
      "stale_cycles=%llu server_timeouts=%llu checksum_errors=%llu wake_p99_us=%.1f "
      "wake_max_us=%.1f step_p50_us=%.1f step_p99_us=%.1f step_max_us=%.1f overruns=%llu "
      "mujoco_warnings=%llu grasps=%llu empty_grasps=%llu held_item=%d\n",
      tag, static_cast<unsigned long long>(s.cycles), s.sim_time_s,
      s.link.server_link ? "linked" : "timeout", s.braking ? 1 : 0,
      static_cast<unsigned long long>(s.brake_engagements),
      static_cast<unsigned long long>(s.link.fresh_commands),
      static_cast<unsigned long long>(s.link.stale_cycles),
      static_cast<unsigned long long>(s.link.server_timeouts),
      static_cast<unsigned long long>(s.link.checksum_errors),
      static_cast<double>(wake.percentile(0.99)) / 1e3, static_cast<double>(wake.max_ns) / 1e3,
      static_cast<double>(loop.percentile(0.5)) / 1e3,
      static_cast<double>(loop.percentile(0.99)) / 1e3, static_cast<double>(loop.max_ns) / 1e3,
      static_cast<unsigned long long>(rt.stats().overruns.load()),
      static_cast<unsigned long long>(s.mujoco_warnings), static_cast<unsigned long long>(s.grasps),
      static_cast<unsigned long long>(s.empty_grasps), s.held_item);
  std::fflush(stdout);
}

bool write_stats(const std::string& path, const rcs::plant::Plant& plant,
                 const rcs::rt::RtThread& rt, const rcs::rt::RtSetupReport& report) {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (f == nullptr) {
    return false;
  }
  const rcs::plant::PlantStats s = plant.stats();
  const auto wake = rt.stats().wakeup_latency.snapshot();
  const auto loop = rt.stats().loop_duration.snapshot();
  auto pct = [](const rcs::rt::HistogramSnapshot& h, const char* name, std::FILE* out) {
    std::fprintf(out,
                 "  \"%s\": {\"count\": %llu, \"p50\": %llu, \"p99\": %llu, \"p99_9\": %llu, "
                 "\"max\": %llu},\n",
                 name, static_cast<unsigned long long>(h.total()),
                 static_cast<unsigned long long>(h.percentile(0.5)),
                 static_cast<unsigned long long>(h.percentile(0.99)),
                 static_cast<unsigned long long>(h.percentile(0.999)),
                 static_cast<unsigned long long>(h.max_ns));
  };
  std::fprintf(f, "{\n");
  std::fprintf(f, "  \"build\": \"%s %s %s sanitizers='%s'\",\n", rcs::build_info::kVersion,
               rcs::build_info::kBuildType, rcs::build_info::kCompiler,
               rcs::build_info::kSanitizers);
  std::fprintf(f, "  \"sched_fifo\": %s, \"pinned\": %s, \"memory_locked\": %s,\n",
               report.sched_fifo ? "true" : "false", report.pinned ? "true" : "false",
               report.memory_locked ? "true" : "false");
  std::fprintf(f, "  \"boxes\": %d, \"seed\": %llu, \"period_ns\": %lld,\n", plant.options().boxes,
               static_cast<unsigned long long>(plant.options().seed),
               static_cast<long long>(plant.options().period_ns));
  pct(wake, "wakeup_latency_ns", f);
  pct(loop, "cycle_duration_ns", f);
  std::fprintf(f,
               "  \"cycles\": %llu, \"overruns\": %llu, \"missed_periods\": %llu, "
               "\"minor_faults_after_warmup\": %lld,\n",
               static_cast<unsigned long long>(rt.stats().cycles.load()),
               static_cast<unsigned long long>(rt.stats().overruns.load()),
               static_cast<unsigned long long>(rt.stats().missed_periods.load()),
               static_cast<long long>(rt.stats().minor_faults_after_warmup.load()));
  std::fprintf(f,
               "  \"sim_time_s\": %.6f, \"brake_engagements\": %llu, \"brake_cycles\": %llu, "
               "\"bad_commands\": %llu, \"saturated_cycles\": %llu, \"mujoco_warnings\": %llu,\n"
               "  \"grasps\": %llu, \"empty_grasps\": %llu, \"held_item\": %d,\n",
               s.sim_time_s, static_cast<unsigned long long>(s.brake_engagements),
               static_cast<unsigned long long>(s.brake_cycles),
               static_cast<unsigned long long>(s.bad_commands),
               static_cast<unsigned long long>(s.saturated_cycles),
               static_cast<unsigned long long>(s.mujoco_warnings),
               static_cast<unsigned long long>(s.grasps),
               static_cast<unsigned long long>(s.empty_grasps), s.held_item);
  std::fprintf(f,
               "  \"link\": {\"reads\": %llu, \"fresh_commands\": %llu, \"stale_cycles\": %llu, "
               "\"server_timeouts\": %llu, \"checksum_errors\": %llu, \"busy_reads\": %llu, "
               "\"seqlock_retries\": %llu, \"server_sessions\": %llu, \"max_stale_streak\": %u}\n",
               static_cast<unsigned long long>(s.link.reads),
               static_cast<unsigned long long>(s.link.fresh_commands),
               static_cast<unsigned long long>(s.link.stale_cycles),
               static_cast<unsigned long long>(s.link.server_timeouts),
               static_cast<unsigned long long>(s.link.checksum_errors),
               static_cast<unsigned long long>(s.link.busy_reads),
               static_cast<unsigned long long>(s.link.seqlock_retries),
               static_cast<unsigned long long>(s.link.server_sessions), s.link.max_stale_streak);
  std::fprintf(f, "}\n");
  return std::fclose(f) == 0;
}

}  // namespace

int main(int argc, char** argv) {
  rcs::plant::PlantOptions options;
  rcs::rt::RtConfig rt_config;
  rt_config.name = "rcs_plant";
  double duration_s = 0.0;
  double status_every_s = 1.0;
  std::string stats_out;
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
        std::printf("rcs_plant %s (%s, %s, sanitizers='%s')\n", rcs::build_info::kVersion,
                    rcs::build_info::kBuildType, rcs::build_info::kCompiler,
                    rcs::build_info::kSanitizers);
        return 0;
      }
      if (arg == "--help") {
        usage(stdout);
        return 0;
      }
      if (arg == "--shm") {
        options.shm_name = value();
      } else if (arg == "--seed") {
        options.seed = std::stoull(value());
      } else if (arg == "--kitchen") {
        options.kitchen = value();
      } else if (arg == "--boxes") {
        options.boxes = std::stoi(value());
      } else if (arg == "--period-us") {
        const long long us = std::stoll(value());
        options.period_ns = us * 1000;
        rt_config.period = std::chrono::microseconds(us);
      } else if (arg == "--server-tolerance") {
        options.server_stale_tolerance = static_cast<std::uint32_t>(std::stoul(value()));
      } else if (arg == "--priority") {
        rt_config.priority = std::stoi(value());
      } else if (arg == "--cpu") {
        rt_config.cpu = std::stoi(value());
      } else if (arg == "--no-mlock") {
        rt_config.lock_memory = false;
      } else if (arg == "--require-rt") {
        rt_config.require_rt = true;
      } else if (arg == "--duration-s") {
        duration_s = std::stod(value());
      } else if (arg == "--unlink") {
        options.unlink_on_exit = true;
      } else if (arg == "--status-every-s") {
        status_every_s = std::stod(value());
      } else if (arg == "--stats-out") {
        stats_out = value();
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

  try {
    rcs::plant::Plant plant(options);
    const auto& drive = plant.drive();
    if (!options.kitchen.empty()) {
      rcs::log::info("rcs_plant: fixed kitchen %s (the --seed and --boxes below are not used)",
                     options.kitchen.c_str());
    }
    rcs::log::info(
        "rcs_plant: image %s, session %016llx, %d items (seed %llu), %d MuJoCo step(s) of %.4f s "
        "per %lld ns cycle, server tolerance %u cycles, drive inertia [%.3f %.3f %.3f %.3f %.3f "
        "%.3f] kg m^2",
        options.shm_name.c_str(), static_cast<unsigned long long>(plant.session()), options.boxes,
        static_cast<unsigned long long>(options.seed), plant.substeps(), plant.timestep_s(),
        static_cast<long long>(options.period_ns), options.server_stale_tolerance, drive.inertia[0],
        drive.inertia[1], drive.inertia[2], drive.inertia[3], drive.inertia[4], drive.inertia[5]);

    rcs::rt::RtThread rt(rt_config,
                         [&plant](const rcs::rt::CycleInfo& info) { return plant.step(info); });
    const rcs::rt::RtSetupReport report = rt.start();
    std::printf("rcs_plant running\n");
    std::fflush(stdout);

    const auto start = std::chrono::steady_clock::now();
    auto next_status = start + std::chrono::duration<double>(status_every_s);
    while (!g_stop.load(std::memory_order_relaxed) && rt.running()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      const auto now = std::chrono::steady_clock::now();
      if (duration_s > 0.0 && now - start >= std::chrono::duration<double>(duration_s)) {
        break;
      }
      if (status_every_s > 0.0 && now >= next_status) {
        next_status += std::chrono::duration<double>(status_every_s);
        print_status(plant, rt, "status");
      }
    }
    rt.request_stop();
    rt.join();
    print_status(plant, rt, "final");
    if (!stats_out.empty() && !write_stats(stats_out, plant, rt, report)) {
      rcs::log::error("cannot write %s", stats_out.c_str());
      return 1;
    }
  } catch (const std::exception& e) {
    rcs::log::error("rcs_plant: %s", e.what());
    return 1;
  }
  return 0;
}
