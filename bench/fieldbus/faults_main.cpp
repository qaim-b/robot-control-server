// rcs_fieldbus_faults: the M3 kill tests, with real processes and SIGKILL.
//
// Experiment "plant_kill" (server sees a fault within 3 cycles):
//   this process = the server: ShmDriver + M6 ControlCycle on a 1 kHz RtThread, jogging joint 0.
//   The cycle callback records every cycle's wake-up time. rcs_plant runs as a child. When the
//   arm is moving, the child is SIGKILLed at t_kill; the ControlCycle's transition to Fault gives
//   the fault cycle f. Cycles after the kill = f - (last cycle that woke at or before t_kill),
//   i.e. the number of server cycles that started after the kill, the fault cycle included.
//
// Experiment "server_kill" (plant brakes within 3 cycles):
//   rcs_plant and a server (this binary with --role server: the same ShmDriver + ControlCycle,
//   jogging) run as children; this process only observes the process image. When the arm is
//   moving, the server is SIGKILLed at t_kill. The observer records the plant's (heartbeat,
//   cycle wake-up time) pairs as they are published; the plant reports the cycle in which its
//   brake began (brake_since_heartbeat). Cycles after the kill = that heartbeat - (last plant
//   cycle that woke at or before t_kill). If the observer missed the cycle right after the kill,
//   the count can only come out too high (conservative); "complete_observation" records whether
//   it saw every cycle around the kill. Then it follows the brake to standstill.
//
// Valid attempts only. On a loaded non-RT VM either loop can stall for several cycles, and a stall
// that coincides with the kill produces a detection that is the stall's false trip, not the
// kill's. An attempt therefore counts only if (a) the link was healthy in the last cycle before the
// kill (no stale streak in progress), (b) kill() returned within 500 us of t_kill (the killer
// thread was not preempted in between), and (c) the victim published nothing after the detection
// (checked from the process image after reaping it). Other attempts are repeated (at most 5 per
// trial) and reported with their reasons, in "discarded_attempts".
//
// Each trial uses a fresh shared-memory name. Kill moments are spread over the cycle phase by a
// random 0-1 ms delay. Exit code 0 only if every trial met "within 3 cycles".
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "bench_env.hpp"
#include "json_writer.hpp"
#include "rcs/control/control_cycle.hpp"
#include "rcs/fieldbus/shared_memory.hpp"
#include "rcs/fieldbus/shm_driver.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/rt_thread.hpp"

extern char** environ;

namespace {

using namespace std::chrono_literals;
using rcs::bench::JsonWriter;
using rcs::fieldbus::FeedbackMsg;

constexpr std::uint32_t kLimitCycles = 3;
constexpr double kJogSpeed = 0.4;  // rad/s, joint 0

struct Options {
  std::string role;
  std::string shm;
  std::string plant_bin;
  std::string experiments{"plant_kill,server_kill"};
  int trials{10};
  int boxes{12};
  int priority{80};
  int server_cpu{-1};
  int plant_cpu{-1};
  std::string out{"-"};
};

std::atomic<bool> g_stop{false};
void on_signal(int /*signo*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

// --- processes ---------------------------------------------------------------------------------

pid_t spawn(const std::string& path, std::vector<std::string> args, const std::string& log) {
  std::vector<char*> argv;
  std::string prog = path;
  argv.push_back(prog.data());
  for (auto& a : args) {
    argv.push_back(a.data());
  }
  argv.push_back(nullptr);
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, log.c_str(),
                                   O_WRONLY | O_CREAT | O_TRUNC, 0644);
  posix_spawn_file_actions_adddup2(&actions, STDOUT_FILENO, STDERR_FILENO);
  pid_t pid = -1;
  const int rc = posix_spawn(&pid, path.c_str(), &actions, nullptr, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  if (rc != 0) {
    throw std::runtime_error("posix_spawn " + path + " failed: " + std::to_string(rc));
  }
  return pid;
}

void reap(pid_t pid, int sig) {
  if (pid <= 0) {
    return;
  }
  if (sig != 0) {
    ::kill(pid, sig);
  }
  int status = 0;
  waitpid(pid, &status, 0);
}

std::vector<std::string> plant_args(const Options& o, const std::string& shm) {
  return {"--shm",
          shm,
          "--boxes",
          std::to_string(o.boxes),
          "--status-every-s",
          "0",
          "--priority",
          std::to_string(o.priority),
          "--cpu",
          std::to_string(o.plant_cpu)};
}

// --- the server: ShmDriver + ControlCycle on an RtThread ---------------------------------------

class Server {
 public:
  static constexpr std::size_t kRing = 1U << 14;  // per-cycle wake times (16 s at 1 kHz)

  Server(const std::string& shm, int priority, int cpu)
      : driver_(driver_config(shm)),
        control_(control_config(), driver_, registry_),
        wake_(std::make_unique<std::array<std::atomic<std::int64_t>, kRing>>()),
        streak_(std::make_unique<std::array<std::atomic<std::uint32_t>, kRing>>()) {
    rcs::rt::RtConfig rt;
    rt.name = "rcs_fb_server";
    rt.priority = priority;
    rt.cpu = cpu;
    loop_ = std::make_unique<rcs::rt::RtThread>(rt, [this](const rcs::rt::CycleInfo& info) {
      (*wake_)[info.cycle % kRing].store(info.wake_ns, std::memory_order_relaxed);
      const rcs::rt::CycleResult result = control_.step(info);
      (*streak_)[info.cycle % kRing].store(driver_.link_stats().current_stale_streak,
                                           std::memory_order_relaxed);
      return result;
    });
    // The image exists as soon as the plant has mapped it, but the plant may still be loading its
    // model. Start the control loop only once the plant's heartbeat moves: a read before that
    // would (correctly) report kNotConnected and fault the controller at start-up.
    const auto deadline = std::chrono::steady_clock::now() + 60s;
    while (!rcs::fieldbus::feedback_writer_alive(driver_.image(), 50ms)) {
      if (std::chrono::steady_clock::now() > deadline) {
        throw std::runtime_error("the plant's heartbeat never started");
      }
    }
    (void)loop_->start();  // falls back to SCHED_OTHER if RT is refused
  }
  ~Server() {
    loop_->request_stop();
    loop_->join();
  }
  Server(const Server&) = delete;
  Server& operator=(const Server&) = delete;
  Server(Server&&) = delete;
  Server& operator=(Server&&) = delete;

  /// Heartbeats until `done()` or the timeout. True if done() became true.
  template <typename Done>
  bool wait(Done done, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      control_.heartbeat();
      std::this_thread::sleep_for(2ms);
    }
    return true;
  }

  bool start_jog() {
    rcs::control::ControlRequest move;
    move.kind = rcs::control::RequestKind::kMove;
    move.id = 1;
    move.jog.velocity[0] = kJogSpeed;
    move.jog.cruise_s = 50.0;  // ControlConfig::max_jog_cruise_s is 60
    return control_.submit(move);
  }

  [[nodiscard]] std::int64_t wake_of(std::uint64_t cycle) const noexcept {
    return (*wake_)[cycle % kRing].load(std::memory_order_relaxed);
  }
  /// The driver's stale streak at the end of `cycle` (0 = that cycle read a fresh sample).
  [[nodiscard]] std::uint32_t streak_of(std::uint64_t cycle) const noexcept {
    return (*streak_)[cycle % kRing].load(std::memory_order_relaxed);
  }

  rcs::fieldbus::ShmDriver& driver() { return driver_; }
  rcs::control::ControlCycle& control() { return control_; }

 private:
  static rcs::control::ControlConfig control_config() {
    rcs::control::ControlConfig cc;
    cc.recovery_cycles = 20;  // quicker Reset after a false trip (default 100)
    return cc;
  }
  static rcs::fieldbus::ShmDriverConfig driver_config(const std::string& shm) {
    rcs::fieldbus::ShmDriverConfig dc;
    dc.shm_name = shm;
    dc.attach_timeout = 60s;  // the plant compiles its MuJoCo model first
    return dc;
  }

  rcs::fieldbus::ShmDriver driver_;
  rcs::obs::MetricsRegistry registry_;
  rcs::control::ControlCycle control_;
  std::unique_ptr<std::array<std::atomic<std::int64_t>, kRing>> wake_;
  std::unique_ptr<std::array<std::atomic<std::uint32_t>, kRing>> streak_;
  std::unique_ptr<rcs::rt::RtThread> loop_;
};

bool moving(Server& s) {
  return s.control().state() == rcs::safety::State::kMoving &&
         std::abs(s.control().snapshot().qd[0]) > 0.75 * kJogSpeed;
}

bool in_fault(Server& s) {
  const auto state = s.control().state();
  return state == rcs::safety::State::kFault || state == rcs::safety::State::kEStop;
}

/// Brings the controller to Moving at jog speed and keeps it there for `settle`. On a non-RT VM a
/// scheduling stall of the plant longer than the stale tolerance is a (correct) plant-lost fault;
/// such a fault before the kill is counted in `false_faults`, reset and retried.
bool jog_steadily(Server& s, std::chrono::milliseconds settle, int& false_faults) {
  for (int attempt = 0; attempt < 200; ++attempt) {
    if (in_fault(s)) {
      ++false_faults;
      rcs::control::ControlRequest reset;
      reset.kind = rcs::control::RequestKind::kReset;
      reset.id = 2;
      if (!s.control().submit(reset) ||
          !s.wait([&] { return s.control().state() == rcs::safety::State::kIdle; }, 5s)) {
        continue;
      }
    }
    if (s.control().state() == rcs::safety::State::kIdle && !s.start_jog()) {
      continue;
    }
    if (!s.wait([&] { return moving(s) || in_fault(s); }, 5s) || in_fault(s)) {
      continue;
    }
    if (!s.wait([&] { return in_fault(s); }, settle)) {
      return true;  // still moving after `settle`
    }
  }
  return false;
}

std::string describe(Server& s, const char* what) {
  const auto snap = s.control().snapshot();
  const auto link = s.driver().link_stats();
  char buf[320];
  std::snprintf(buf, sizeof buf,
                "%s (state %s, fault %s, qd0 %.3f, last read %s, fresh %llu, missed %llu, "
                "lost %llu, plant status 0x%x)",
                what, rcs::safety::to_string(snap.state), rcs::control::to_string(snap.fault),
                snap.qd[0], rcs::driver::to_string(s.driver().status().last_read),
                static_cast<unsigned long long>(link.fresh_samples),
                static_cast<unsigned long long>(link.missed_cycles),
                static_cast<unsigned long long>(link.plant_lost_events), link.plant_status);
  return buf;
}

int run_server_role(const Options& o) {
  struct sigaction action {};
  action.sa_handler = &on_signal;
  sigemptyset(&action.sa_mask);
  sigaction(SIGTERM, &action, nullptr);
  sigaction(SIGINT, &action, nullptr);
  Server server(o.shm, o.priority, o.server_cpu);
  int false_faults = 0;
  while (!g_stop.load(std::memory_order_relaxed)) {
    if (!jog_steadily(server, 0ms, false_faults)) {
      std::fprintf(stderr, "%s\n", describe(server, "server: cannot jog").c_str());
      return 1;
    }
    // Jog until stopped; recover (and count) a false fault caused by a VM stall.
    server.wait([&] { return g_stop.load(std::memory_order_relaxed) || in_fault(server); }, 24h);
    if (in_fault(server)) {
      std::fprintf(stderr, "%s\n", describe(server, "server: false fault, resetting").c_str());
    }
  }
  return 0;
}

// --- experiment: kill the plant ----------------------------------------------------------------

struct PlantKillTrial {
  bool ok{false};
  std::string error;
  std::uint64_t cycles_after_kill{0};
  double fault_after_kill_ms{0.0};
  std::string fault_code;
  std::string last_read;
  std::uint64_t missed_cycles{0};
  std::uint64_t bridged_cycles{0};
  double qd0_at_kill{0.0};
  int false_faults_before_kill{0};
  double kill_call_us{0.0};  ///< duration of the kill() call (t_kill is taken before it)
  /// Non-empty: the attempt is not a valid measurement of this check and is repeated (see main).
  std::string invalid;
  std::vector<std::string> discarded;  ///< reasons of the repeated attempts
};

// An attempt measures "kill -> detection" only if the link was healthy when the kill was sent and
// the victim published nothing after the detection. Otherwise a VM stall coincided with the kill
// (the detection would then be a stall's false trip, not the kill's), or the killer thread was
// preempted between taking t_kill and calling kill(). Such attempts are repeated and reported.
constexpr double kMaxKillCallUs = 500.0;

PlantKillTrial plant_kill_trial(const Options& o, const std::string& shm, std::mt19937_64& rng) {
  PlantKillTrial t;
  const std::string log = "/tmp" + shm + ".plant.log";
  rcs::fieldbus::SharedMemory::unlink(shm);
  pid_t plant = spawn(o.plant_bin, plant_args(o, shm), log);
  try {
    Server server(shm, o.priority, o.server_cpu);
    const bool jogging = jog_steadily(server, 30ms, t.false_faults_before_kill);
    if (!jogging) {
      throw std::runtime_error(describe(server, "the arm did not start moving"));
    }
    rcs::control::TransitionRecord rec;
    while (server.control().poll_transition(rec)) {
    }
    t.qd0_at_kill = server.control().snapshot().qd[0];
    std::this_thread::sleep_for(std::chrono::microseconds(rng() % 1000));

    const std::int64_t t_kill = rcs::rt::now_ns();
    ::kill(plant, SIGKILL);
    t.kill_call_us = static_cast<double>(rcs::rt::now_ns() - t_kill) * 1e-3;

    std::optional<rcs::control::TransitionRecord> fault;
    server.wait(
        [&] {
          while (server.control().poll_transition(rec)) {
            if (!fault && rec.to == rcs::safety::State::kFault &&
                rec.outcome == rcs::safety::Outcome::kAccepted) {
              fault = rec;
            }
          }
          return fault.has_value();
        },
        3s);
    if (!fault) {
      throw std::runtime_error("no Fault within 3 s of the kill");
    }
    if (server.wake_of(fault->cycle) <= t_kill) {
      throw std::runtime_error("false fault just before the kill");
    }
    std::uint64_t c = fault->cycle;
    while (c > 0 && server.wake_of(c) > t_kill) {
      --c;
    }
    t.cycles_after_kill = fault->cycle - c;
    t.fault_after_kill_ms = static_cast<double>(server.wake_of(fault->cycle) - t_kill) * 1e-6;
    t.fault_code = rcs::control::to_string(fault->fault);

    // Validity. The plant is reaped first, so the image now holds the last feedback it ever wrote.
    reap(plant, 0);
    plant = -1;
    FeedbackMsg last{};
    const bool have_last = server.driver().image().feedback.load_bounded(last, 64);
    if (server.streak_of(c) != 0) {
      t.invalid = "link already stale at the kill (stall)";
    } else if (t.kill_call_us > kMaxKillCallUs) {
      t.invalid = "kill() call took > 500 us (killer preempted)";
    } else if (!have_last || last.stamp_ns >= server.wake_of(fault->cycle)) {
      t.invalid = "plant published after the fault (stall coincided with the kill)";
    }
    t.last_read = rcs::driver::to_string(server.driver().status().last_read);
    const auto link = server.driver().link_stats();
    t.missed_cycles = link.missed_cycles;
    t.bridged_cycles = link.bridged_cycles;
    t.ok = t.invalid.empty() && t.cycles_after_kill <= kLimitCycles;
  } catch (const std::exception& e) {
    t.error = e.what();
  }
  reap(plant, SIGKILL);
  rcs::fieldbus::SharedMemory::unlink(shm);
  if (t.ok) {
    std::remove(log.c_str());
  }
  return t;
}

// --- experiment: kill the server ---------------------------------------------------------------

struct ServerKillTrial {
  bool ok{false};
  std::string error;
  std::uint64_t cycles_after_kill{0};
  bool complete_observation{false};
  double brake_after_kill_ms{0.0};
  double qd0_at_brake{0.0};
  double stop_time_ms{0.0};
  double stop_distance_rad{0.0};
  double max_brake_torque0{0.0};
  double kill_call_us{0.0};
  std::string invalid;
  std::vector<std::string> discarded;
};

/// Thrown when an attempt turns out not to be a valid measurement (see kMaxKillCallUs).
struct InvalidAttempt : std::runtime_error {
  using std::runtime_error::runtime_error;
};

double max_abs(const rcs::driver::JointVector& v) {
  double m = 0.0;
  for (const double x : v) {
    m = std::max(m, std::abs(x));
  }
  return m;
}

ServerKillTrial server_kill_trial(const Options& o, const std::string& shm, const std::string& self,
                                  std::mt19937_64& rng) {
  ServerKillTrial t;
  const std::string plant_log = "/tmp" + shm + ".plant.log";
  const std::string server_log = "/tmp" + shm + ".server.log";
  rcs::fieldbus::SharedMemory::unlink(shm);
  const pid_t plant = spawn(o.plant_bin, plant_args(o, shm), plant_log);
  pid_t server = -1;
  try {
    const auto map = rcs::fieldbus::ImageMapping::attach(shm, 60s);
    const auto& feedback = map.image().feedback;
    server = spawn(self,
                   {"--role", "server", "--shm", shm, "--priority", std::to_string(o.priority),
                    "--server-cpu", std::to_string(o.server_cpu)},
                   server_log);
    auto latest = [&](FeedbackMsg& fb) { return feedback.load_bounded(fb, 64) && fb.session != 0; };

    // Wait until the plant follows the server and the arm moves at jog speed.
    FeedbackMsg fb{};
    const auto deadline = std::chrono::steady_clock::now() + 120s;
    int good = 0;
    while (good < 100) {  // ~100 ms of steady following
      if (std::chrono::steady_clock::now() > deadline) {
        char buf[160];
        std::snprintf(buf, sizeof buf,
                      "the plant never followed the server (status 0x%x, qd0 %.3f, heartbeat %llu)",
                      fb.status, fb.qd[0], static_cast<unsigned long long>(fb.heartbeat));
        throw std::runtime_error(buf);
      }
      std::this_thread::sleep_for(1ms);
      const bool following = latest(fb) && (fb.status & rcs::fieldbus::kStatusServerLink) != 0 &&
                             (fb.status & rcs::fieldbus::kStatusBraking) == 0 &&
                             std::abs(fb.qd[0]) > 0.75 * kJogSpeed;
      good = following ? good + 1 : 0;
    }

    // Observe every plant cycle around the kill: its wake-up time and how many cycles the plant
    // had then gone without a fresh command.
    struct Seen {
      std::int64_t wake_ns;
      std::uint32_t cmd_stale_cycles;
    };
    std::map<std::uint64_t, Seen> seen;  // plant heartbeat -> cycle
    auto observe = [&]() -> bool {
      if (!latest(fb)) {
        return false;
      }
      seen.emplace(fb.heartbeat, Seen{fb.cycle_wake_ns, fb.cmd_stale_cycles});
      return true;
    };
    const auto pre_until =
        std::chrono::steady_clock::now() + std::chrono::microseconds(1000 + rng() % 1000);
    while (std::chrono::steady_clock::now() < pre_until) {
      observe();
    }
    const std::int64_t t_kill = rcs::rt::now_ns();
    ::kill(server, SIGKILL);
    t.kill_call_us = static_cast<double>(rcs::rt::now_ns() - t_kill) * 1e-3;

    const auto brake_deadline = std::chrono::steady_clock::now() + 3s;
    while (!(observe() && (fb.status & rcs::fieldbus::kStatusBraking) != 0)) {
      if (std::chrono::steady_clock::now() > brake_deadline) {
        throw std::runtime_error("the plant did not brake within 3 s");
      }
    }
    const FeedbackMsg braked = fb;
    std::uint64_t at_kill = 0;
    for (const auto& [hb, s] : seen) {
      if (s.wake_ns <= t_kill) {
        at_kill = std::max(at_kill, hb);
      }
    }
    if (at_kill == 0) {
      throw std::runtime_error("no plant cycle observed before the kill");
    }
    if (braked.brake_since_heartbeat <= at_kill) {
      throw InvalidAttempt("plant already braking at the kill (server stall)");
    }
    if (seen.at(at_kill).cmd_stale_cycles != 0) {
      throw InvalidAttempt("link already stale at the kill (stall)");
    }
    if (t.kill_call_us > kMaxKillCallUs) {
      throw InvalidAttempt("kill() call took > 500 us (killer preempted)");
    }
    t.cycles_after_kill = braked.brake_since_heartbeat - at_kill;
    t.complete_observation = true;
    for (std::uint64_t hb = at_kill; hb <= braked.brake_since_heartbeat; ++hb) {
      t.complete_observation = t.complete_observation && seen.count(hb) != 0;
    }
    t.brake_after_kill_ms = static_cast<double>(braked.brake_since_ns - t_kill) * 1e-6;
    t.qd0_at_brake = braked.qd[0];

    // Follow the brake to standstill. A brake that ends means a live server sent fresh commands
    // again: the brake was a stall's false trip that coincided with the kill.
    const double q0 = braked.q[0];
    const auto rest_deadline = std::chrono::steady_clock::now() + 5s;
    while (!(observe() && max_abs(fb.qd) < 0.01)) {
      if ((fb.status & rcs::fieldbus::kStatusBraking) == 0) {
        throw InvalidAttempt("plant left the brake (server still alive at the brake)");
      }
      t.max_brake_torque0 = std::max(t.max_brake_torque0, std::abs(fb.tau[0]));
      if (std::chrono::steady_clock::now() > rest_deadline) {
        throw std::runtime_error("the arm did not come to rest within 5 s");
      }
    }
    t.stop_time_ms = static_cast<double>(fb.cycle_wake_ns - braked.brake_since_ns) * 1e-6;
    t.stop_distance_rad = std::abs(fb.q[0] - q0);

    // The server is reaped: the plant's echo of the last command it received must be the one it
    // already had when the brake began.
    reap(server, 0);
    server = -1;
    if (!latest(fb) || fb.cmd_heartbeat != braked.cmd_heartbeat ||
        fb.cmd_session != braked.cmd_session) {
      throw InvalidAttempt(
          "server published after the brake began (stall coincided with the kill)");
    }
    t.ok = t.cycles_after_kill <= kLimitCycles;
  } catch (const InvalidAttempt& e) {
    t.invalid = e.what();
  } catch (const std::exception& e) {
    t.error = e.what();
  }
  reap(server, SIGKILL);
  reap(plant, SIGTERM);
  rcs::fieldbus::SharedMemory::unlink(shm);
  if (t.ok) {
    std::remove(plant_log.c_str());
    std::remove(server_log.c_str());
  }
  return t;
}

// --- report ------------------------------------------------------------------------------------

template <typename Trial>
void summary(JsonWriter& json, const std::vector<Trial>& trials, bool& all_ok) {
  std::array<std::uint64_t, 6> hist{};  // cycles 0..4, 5+
  std::uint64_t worst = 0;
  int passed = 0;
  std::map<std::string, std::uint64_t> discarded;
  for (const auto& t : trials) {
    if (t.error.empty()) {
      ++hist[std::min<std::uint64_t>(t.cycles_after_kill, hist.size() - 1)];
      worst = std::max(worst, t.cycles_after_kill);
    }
    passed += t.ok ? 1 : 0;
    for (const auto& reason : t.discarded) {
      ++discarded[reason];
    }
  }
  const bool ok = passed == static_cast<int>(trials.size()) && !trials.empty();
  all_ok = all_ok && ok;
  json.field("trials", static_cast<std::uint64_t>(trials.size()));
  json.field("passed", passed);
  json.field("limit_cycles", static_cast<std::uint64_t>(kLimitCycles));
  json.field("max_cycles_after_kill", worst);
  json.begin_array("cycles_after_kill_histogram_0_to_5plus");
  json.row(std::vector<std::uint64_t>(hist.begin(), hist.end()));
  json.end_array();
  json.field("result", ok ? "PASS" : "FAIL");
  std::uint64_t total = 0;
  json.begin_object("discarded_attempts_by_reason");
  for (const auto& [reason, count] : discarded) {
    json.field(reason, count);
    total += count;
  }
  json.end_object();
  json.field("discarded_attempts", total);
}

std::string join(const std::vector<std::string>& items) {
  std::string out;
  for (const auto& s : items) {
    out += (out.empty() ? "" : "; ") + s;
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "missing value for %s\n", arg.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--role") {
      o.role = value();
    } else if (arg == "--shm") {
      o.shm = value();
    } else if (arg == "--plant-bin") {
      o.plant_bin = value();
    } else if (arg == "--experiments") {
      o.experiments = value();
    } else if (arg == "--trials") {
      o.trials = std::stoi(value());
    } else if (arg == "--boxes") {
      o.boxes = std::stoi(value());
    } else if (arg == "--priority") {
      o.priority = std::stoi(value());
    } else if (arg == "--server-cpu") {
      o.server_cpu = std::stoi(value());
    } else if (arg == "--plant-cpu") {
      o.plant_cpu = std::stoi(value());
    } else if (arg == "--out") {
      o.out = value();
    } else {
      std::fprintf(stderr,
                   "usage: rcs_fieldbus_faults --plant-bin PATH [--experiments "
                   "plant_kill,server_kill] [--trials N] [--boxes B] [--priority P] "
                   "[--server-cpu C] [--plant-cpu C] [--out FILE]\n");
      return 2;
    }
  }
  if (o.role == "server") {
    try {
      return run_server_role(o);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "server: %s\n", e.what());
      return 1;
    }
  }
  if (o.plant_bin.empty()) {
    std::fprintf(stderr, "--plant-bin is required\n");
    return 2;
  }
  char self_buf[4096] = {};
  const ssize_t n = ::readlink("/proc/self/exe", self_buf, sizeof self_buf - 1);
  const std::string self = n > 0 ? std::string(self_buf, static_cast<std::size_t>(n)) : argv[0];
  std::mt19937_64 rng(static_cast<std::uint64_t>(rcs::rt::now_ns()));
  const std::string base = "/rcs_faults_" + std::to_string(::getpid());
  const bool do_plant = o.experiments.find("plant_kill") != std::string::npos;
  const bool do_server = o.experiments.find("server_kill") != std::string::npos;

  // Repeats an attempt that was not a valid measurement (InvalidAttempt / kMaxKillCallUs), at most
  // kMaxAttempts times; the reasons are kept in the trial and reported.
  constexpr int kMaxAttempts = 5;
  auto run_trial = [&](auto attempt) {
    auto t = attempt(0);
    std::vector<std::string> discarded;
    for (int a = 1; !t.invalid.empty() && a < kMaxAttempts; ++a) {
      discarded.push_back(t.invalid);
      t = attempt(a);
    }
    if (!t.invalid.empty()) {
      discarded.push_back(t.invalid);
      t.error = "no valid attempt in " + std::to_string(kMaxAttempts);
    }
    t.discarded = std::move(discarded);
    return t;
  };

  std::vector<PlantKillTrial> plant_trials;
  std::vector<ServerKillTrial> server_trials;
  for (int k = 0; k < o.trials; ++k) {
    const std::string tag = std::to_string(k) + "_";
    if (do_plant) {
      plant_trials.push_back(run_trial(
          [&](int a) { return plant_kill_trial(o, base + "_p" + tag + std::to_string(a), rng); }));
      const auto& t = plant_trials.back();
      std::fprintf(stderr, "plant_kill  %2d: %s cycles=%llu %.3f ms fault=%s discarded=%zu %s\n", k,
                   t.ok ? "ok  " : "FAIL", static_cast<unsigned long long>(t.cycles_after_kill),
                   t.fault_after_kill_ms, t.fault_code.c_str(), t.discarded.size(),
                   t.error.c_str());
    }
    if (do_server) {
      server_trials.push_back(run_trial([&](int a) {
        return server_kill_trial(o, base + "_s" + tag + std::to_string(a), self, rng);
      }));
      const auto& t = server_trials.back();
      std::fprintf(stderr, "server_kill %2d: %s cycles=%llu %.3f ms stop %.1f ms %.4f rad %s %s\n",
                   k, t.ok ? "ok  " : "FAIL", static_cast<unsigned long long>(t.cycles_after_kill),
                   t.brake_after_kill_ms, t.stop_time_ms, t.stop_distance_rad,
                   t.complete_observation ? "" : "(incomplete observation)", t.error.c_str());
    }
  }

  bool all_ok = true;
  JsonWriter json;
  json.field("benchmark", "M3 kill tests (SIGKILL)");
  json.field("boxes", o.boxes);
  json.field("priority", o.priority);
  json.field("server_cpu", o.server_cpu);
  json.field("plant_cpu", o.plant_cpu);
  json.field("jog_speed_rad_s", kJogSpeed);
  if (do_plant) {
    json.begin_object("plant_kill");
    json.field("check", "Server raises a fault within 3 server cycles of the plant's SIGKILL");
    summary(json, plant_trials, all_ok);
    json.begin_array("runs");
    for (const auto& t : plant_trials) {
      json.begin_object();
      json.field("ok", t.ok);
      json.field("error", t.error);
      json.field("cycles_after_kill", t.cycles_after_kill);
      json.field("fault_after_kill_ms", t.fault_after_kill_ms);
      json.field("fault_code", t.fault_code);
      json.field("driver_last_read", t.last_read);
      json.field("missed_cycles", t.missed_cycles);
      json.field("bridged_cycles", t.bridged_cycles);
      json.field("qd0_at_kill", t.qd0_at_kill);
      json.field("false_faults_before_kill", t.false_faults_before_kill);
      json.field("kill_call_us", t.kill_call_us);
      json.field("discarded_attempts", join(t.discarded));
      json.end_object();
    }
    json.end_array();
    json.end_object();
  }
  if (do_server) {
    json.begin_object("server_kill");
    json.field("check",
               "Plant applies its safe brake within 3 plant cycles of the server's SIGKILL");
    summary(json, server_trials, all_ok);
    json.begin_array("runs");
    for (const auto& t : server_trials) {
      json.begin_object();
      json.field("ok", t.ok);
      json.field("error", t.error);
      json.field("cycles_after_kill", t.cycles_after_kill);
      json.field("complete_observation", t.complete_observation);
      json.field("brake_after_kill_ms", t.brake_after_kill_ms);
      json.field("qd0_at_brake", t.qd0_at_brake);
      json.field("stop_time_ms", t.stop_time_ms);
      json.field("stop_distance_rad", t.stop_distance_rad);
      json.field("max_brake_torque0_nm", t.max_brake_torque0);
      json.field("kill_call_us", t.kill_call_us);
      json.field("discarded_attempts", join(t.discarded));
      json.end_object();
    }
    json.end_array();
    json.end_object();
  }
  rcs::bench::write_environment(json);
  if (!json.write_file(o.out)) {
    std::fprintf(stderr, "cannot write %s\n", o.out.c_str());
    return 1;
  }
  return all_ok ? 0 : 1;
}
