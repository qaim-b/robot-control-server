// rcs_fieldbus_rtt: the server side of the M3 round-trip measurement.
//
// Attaches a ShmDriver to a running rcs_plant and runs a 1 kHz RtThread that, every cycle, reads
// the plant's state and writes a velocity command (a slow sine on every joint, so the arm really
// moves). The ShmDriver records, for every command the plant echoes back:
//   round_trip   server write -> server read of the feedback produced with that command
//   to_plant     server write -> plant read
//   plant_step   plant read   -> plant write (drive law + MuJoCo step)
//   to_server    plant write  -> server read
// plus the round trip counted in server cycles, missed cycles, stale streaks and plant-lost
// events. Everything is written as JSON together with the machine and kernel.
//
//   rcs_fieldbus_rtt --shm /rcs_fieldbus --duration-s 60 --cpu 2 --out m3_rtt.json
#include <signal.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>

#include "bench_env.hpp"
#include "json_writer.hpp"
#include "rcs/fieldbus/shared_memory.hpp"
#include "rcs/fieldbus/shm_driver.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

using rcs::bench::JsonWriter;
using rcs::driver::DriverResult;

std::atomic<bool> g_stop{false};
void on_signal(int /*signo*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

constexpr std::size_t kResultKinds = 6;  // DriverResult values

void write_latency(JsonWriter& json, const char* key, const rcs::rt::LatencyHistogram& h) {
  const auto snap = h.snapshot();
  json.begin_object(key);
  rcs::bench::write_percentiles(json, "ns", snap);
  rcs::bench::write_buckets(json, "buckets", snap);
  json.end_object();
}

}  // namespace

int main(int argc, char** argv) {
  rcs::fieldbus::ShmDriverConfig dc;
  rcs::rt::RtConfig rt;
  rt.name = "rcs_fb_server";
  rt.warmup_cycles = 1000;
  double duration_s = 60.0;
  double amplitude = 0.2;   // rad/s
  double frequency = 0.25;  // Hz
  std::string out = "-";
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "missing value for %s\n", arg.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--shm") {
      dc.shm_name = value();
    } else if (arg == "--duration-s") {
      duration_s = std::stod(value());
    } else if (arg == "--tolerance") {
      dc.stale_tolerance = static_cast<std::uint32_t>(std::stoul(value()));
    } else if (arg == "--attach-timeout-s") {
      dc.attach_timeout = std::chrono::milliseconds(static_cast<long>(std::stod(value()) * 1e3));
    } else if (arg == "--priority") {
      rt.priority = std::stoi(value());
    } else if (arg == "--cpu") {
      rt.cpu = std::stoi(value());
    } else if (arg == "--no-mlock") {
      rt.lock_memory = false;
    } else if (arg == "--amplitude") {
      amplitude = std::stod(value());
    } else if (arg == "--out") {
      out = value();
    } else {
      std::fprintf(stderr,
                   "usage: rcs_fieldbus_rtt [--shm NAME] [--duration-s S (0 = until SIGTERM)] "
                   "[--tolerance N] [--priority P] [--cpu C] [--no-mlock] [--amplitude RAD_S] "
                   "[--attach-timeout-s S] [--out FILE]\n");
      return 2;
    }
  }
  struct sigaction action {};
  action.sa_handler = &on_signal;
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);

  try {
    rcs::fieldbus::ShmDriver driver(dc);
    // Start the loop only once the plant's heartbeat moves: before that every read would be
    // kNotConnected and pollute the counts.
    const auto alive_deadline = std::chrono::steady_clock::now() + dc.attach_timeout;
    while (!rcs::fieldbus::feedback_writer_alive(driver.image(), std::chrono::milliseconds(50))) {
      if (std::chrono::steady_clock::now() > alive_deadline) {
        throw std::runtime_error("the plant's heartbeat never started");
      }
    }
    std::array<std::atomic<std::uint64_t>, kResultKinds> results{};
    const rcs::driver::JointVector tau_limit{150.0, 150.0, 150.0, 28.0, 28.0, 28.0};
    const double period_s = static_cast<double>(rt.period.count()) * 1e-9;
    rcs::driver::JointState state{};

    rcs::rt::RtThread loop(rt, [&](const rcs::rt::CycleInfo& info) {
      const DriverResult r = driver.read(state);
      auto& slot = results[static_cast<std::size_t>(r) % kResultKinds];
      slot.store(slot.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
      rcs::driver::JointCommand cmd;
      cmd.seq = info.cycle;
      cmd.mode = rcs::driver::CommandMode::kVelocity;
      const double t = static_cast<double>(info.cycle) * period_s;
      for (std::size_t j = 0; j < rcs::driver::kNumJoints; ++j) {
        // A slow sine per joint (phase-shifted): about ±0.13 rad around the start pose.
        cmd.qd[j] =
            amplitude * std::sin(2.0 * std::numbers::pi * frequency * t + static_cast<double>(j));
      }
      cmd.tau_limit = tau_limit;
      static_cast<void>(driver.write(cmd));
      return rcs::rt::CycleResult::kContinue;
    });
    const rcs::rt::RtSetupReport report = loop.start();
    const auto start = std::chrono::steady_clock::now();
    while (!g_stop.load(std::memory_order_relaxed)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      if (duration_s > 0.0 &&
          std::chrono::steady_clock::now() - start >= std::chrono::duration<double>(duration_s)) {
        break;
      }
    }
    loop.request_stop();
    loop.join();
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    const auto link = driver.link_stats();
    const auto& lat = driver.latency();
    JsonWriter json;
    json.field("benchmark", "M3 fieldbus round trip (server side)");
    json.field("shm", dc.shm_name);
    json.field("duration_s", elapsed);
    json.field("stale_tolerance", static_cast<std::uint64_t>(dc.stale_tolerance));
    json.field("period_ns", static_cast<std::int64_t>(rt.period.count()));
    json.begin_object("server_rt");
    json.field("sched_fifo", report.sched_fifo);
    json.field("priority", report.priority);
    json.field("pinned", report.pinned);
    json.field("cpu", report.cpu);
    json.field("memory_locked", report.memory_locked);
    json.field("cycles", loop.stats().cycles.load());
    json.field("overruns", loop.stats().overruns.load());
    json.field("missed_periods", loop.stats().missed_periods.load());
    json.field("minor_faults_after_warmup", loop.stats().minor_faults_after_warmup.load());
    rcs::bench::write_percentiles(json, "wakeup_latency_ns",
                                  loop.stats().wakeup_latency.snapshot());
    rcs::bench::write_percentiles(json, "cycle_duration_ns", loop.stats().loop_duration.snapshot());
    json.end_object();
    json.begin_object("read_results");
    for (std::size_t k = 0; k < kResultKinds; ++k) {
      json.field(rcs::driver::to_string(static_cast<DriverResult>(k)), results[k].load());
    }
    json.end_object();
    json.begin_object("link");
    json.field("commands_written", link.commands_written);
    json.field("fresh_samples", link.fresh_samples);
    json.field("missed_cycles", link.missed_cycles);
    json.field("bridged_cycles", link.bridged_cycles);
    json.field("plant_lost_events", link.plant_lost_events);
    json.field("checksum_errors", link.checksum_errors);
    json.field("busy_reads", link.busy_reads);
    json.field("seqlock_retries", link.seqlock_retries);
    json.field("device_fault_reads", link.device_fault_reads);
    json.field("max_stale_streak", static_cast<std::uint64_t>(link.max_stale_streak));
    json.begin_array("stale_streaks_1_to_8plus");
    json.row(std::vector<std::uint64_t>(link.stale_streaks.begin(), link.stale_streaks.end()));
    json.end_array();
    json.begin_array("round_trip_cycles_1_to_6plus");
    json.row(
        std::vector<std::uint64_t>(link.round_trip_cycles.begin(), link.round_trip_cycles.end()));
    json.end_array();
    json.end_object();
    json.begin_object("latency");
    write_latency(json, "round_trip", lat.round_trip);
    write_latency(json, "to_plant", lat.to_plant);
    write_latency(json, "plant_step", lat.plant_step);
    write_latency(json, "to_server", lat.to_server);
    json.end_object();
    rcs::bench::write_environment(json);
    if (!json.write_file(out)) {
      std::fprintf(stderr, "cannot write %s\n", out.c_str());
      return 1;
    }
    const auto rtt = lat.round_trip.snapshot();
    std::fprintf(stderr,
                 "rtt: %.1f s, %llu round trips, p50 %.1f us, p99 %.1f us, max %.1f us; missed "
                 "cycles %llu, plant lost %llu, checksum errors %llu\n",
                 elapsed, static_cast<unsigned long long>(rtt.total()),
                 static_cast<double>(rtt.percentile(0.5)) / 1e3,
                 static_cast<double>(rtt.percentile(0.99)) / 1e3,
                 static_cast<double>(rtt.max_ns) / 1e3,
                 static_cast<unsigned long long>(link.missed_cycles),
                 static_cast<unsigned long long>(link.plant_lost_events),
                 static_cast<unsigned long long>(link.checksum_errors));
  } catch (const std::exception& e) {
    std::fprintf(stderr, "rcs_fieldbus_rtt: %s\n", e.what());
    return 1;
  }
  return 0;
}
