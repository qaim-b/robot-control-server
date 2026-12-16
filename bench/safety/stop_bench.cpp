// M6 stop measurement: how long and how far the arm travels after a stop is triggered.
//
//   heartbeat  the client goes silent mid-motion; after heartbeat_timeout the watchdog fires
//              HeartbeatLost and the controller runs a synchronized controlled stop
//              (every joint decelerates at a_i = v_i / T, T = max |v_i| / a_max_i).
//   estop      EStopPressed: brake command (zero velocity, torque limited to brake_tau_limit).
//
// For each trigger and each speed (a fraction of the velocity limits; joint 1 runs at the full
// fraction, the others at 0.3 to 1.0 of it) it runs --reps trials on a real RtThread at 1 kHz,
// ControlCycle and the FakeDriver on its real-time clock, and records the controller's
// StopReport (trigger -> standstill, measured in RT cycles) next to the prediction:
//   heartbeat  the controller's own plan (T and v_i T / 2 per joint, from the speed at trigger)
//   estop      the fake plant's model: torque-saturated deceleration a_b = brake_tau / inertia
//              down to v_sat = brake_tau / (gain * inertia), then the velocity loop's first-order
//              decay (time constant 1/gain) down to the standstill threshold
// so a mismatch would show a bug in the stop logic or in the measurement. Path-exact stopping
// (staying on a planned Cartesian path) comes with the M5 trajectory; this is the joint-space
// stop that M5 will call.
//
//   rcs_bench_stop [--speeds 0.25,0.5,0.75,1] [--reps 5] [--triggers heartbeat,estop]
//                  [--priority 80] [--cpu -1] [--out FILE.json]
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "bench_env.hpp"
#include "json_writer.hpp"
#include "rcs/control/control_cycle.hpp"
#include "rcs/driver/fake_driver.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::control::ControlConfig;
using rcs::control::ControlCycle;
using rcs::control::ControlRequest;
using rcs::control::RequestKind;
using rcs::control::StopKind;
using rcs::control::StopReport;
using rcs::driver::JointVector;
using rcs::driver::kNumJoints;
using rcs::safety::State;

// Joint i runs at kShape[i] * speed * velocity_limit[i].
constexpr JointVector kShape{1.0, -0.8, 0.6, 1.0, -0.5, 0.3};

struct Options {
  std::vector<double> speeds{0.25, 0.5, 0.75, 1.0};
  std::vector<std::string> triggers{"heartbeat", "estop"};
  int reps{5};
  int priority{80};
  int cpu{-1};
  std::string out{"-"};
};

std::vector<std::string> split(const std::string& s) {
  std::vector<std::string> out;
  std::size_t start = 0;
  while (start <= s.size()) {
    const auto comma = s.find(',', start);
    out.push_back(s.substr(start, comma == std::string::npos ? std::string::npos : comma - start));
    if (comma == std::string::npos) {
      break;
    }
    start = comma + 1;
  }
  return out;
}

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
    if (arg == "--speeds") {
      o.speeds.clear();
      for (const auto& s : split(value())) {
        o.speeds.push_back(std::stod(s));
      }
    } else if (arg == "--triggers") {
      o.triggers = split(value());
    } else if (arg == "--reps") {
      o.reps = std::stoi(value());
    } else if (arg == "--priority") {
      o.priority = std::stoi(value());
    } else if (arg == "--cpu") {
      o.cpu = std::stoi(value());
    } else if (arg == "--out") {
      o.out = value();
    } else {
      throw std::invalid_argument("unknown option " + arg);
    }
  }
  for (const auto& t : o.triggers) {
    if (t != "heartbeat" && t != "estop") {
      throw std::invalid_argument("--triggers: heartbeat or estop, got " + t);
    }
  }
  return o;
}

struct Prediction {
  double time_s{0.0};
  double distance_rad{0.0};  // largest over the joints
};

/// The FakeDriver's brake: saturated deceleration, then first-order decay to the threshold.
Prediction predict_brake(const rcs::driver::FakeDriverConfig& plant, const ControlConfig& control,
                         const JointVector& v0) {
  Prediction p;
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    const double v = std::abs(v0[j]);
    const double tau = std::min(control.brake_tau_limit[j], plant.tau_max[j]);
    const double a = tau / plant.inertia[j];
    const double v_sat = tau / (plant.velocity_gain * plant.inertia[j]);
    const double thr = control.standstill_velocity;
    double t = 0.0;
    double d = 0.0;
    double v_tail = v;
    if (v > v_sat) {
      t += (v - v_sat) / a;
      d += (v * v - v_sat * v_sat) / (2.0 * a);
      v_tail = v_sat;
    }
    if (v_tail > thr) {
      t += std::log(v_tail / thr) / plant.velocity_gain;
      d += (v_tail - thr) / plant.velocity_gain;
    }
    p.time_s = std::max(p.time_s, t);
    p.distance_rad = std::max(p.distance_rad, d);
  }
  return p;
}

struct Trial {
  std::string trigger;
  double speed{0.0};
  int rep{0};
  bool ok{false};
  std::string error;
  int attempts{0};
  StopReport stop{};
  double detect_ms{std::nan("")};  // heartbeat: last beat -> trigger
  Prediction predicted{};
  std::uint64_t overruns_during_stop{0};
  bool sched_fifo{false};
};

class Rig {
 public:
  Rig(const Options& o, ControlConfig control)
      : driver_(plant_config()),
        cycle_(control, driver_, registry_, nullptr),
        rt_(rt_config(o), [this](const rcs::rt::CycleInfo& info) { return cycle_.step(info); }) {
    report_ = rt_.start();
    client_ = std::thread([this] {
      while (!quit_.load()) {
        if (beating_.load()) {
          cycle_.heartbeat();
        }
        std::this_thread::sleep_for(10ms);
      }
    });
  }
  ~Rig() {
    quit_.store(true);
    client_.join();
    rt_.request_stop();
    rt_.join();
  }
  Rig(const Rig&) = delete;
  Rig& operator=(const Rig&) = delete;
  Rig(Rig&&) = delete;
  Rig& operator=(Rig&&) = delete;

  static rcs::driver::FakeDriverConfig plant_config() {
    rcs::driver::FakeDriverConfig c;
    c.clock = rcs::driver::PlantClock::kMonotonic;
    return c;
  }
  static rcs::rt::RtConfig rt_config(const Options& o) {
    rcs::rt::RtConfig c;
    c.period = 1ms;
    c.priority = o.priority;
    c.cpu = o.cpu;
    c.warmup_cycles = 100;
    c.name = "rcs_stop_bench";
    return c;
  }

  static bool wait_until(const std::function<bool()>& done, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(500us);
    }
    return true;
  }

  rcs::obs::MetricsRegistry registry_;
  rcs::driver::FakeDriver driver_;
  ControlCycle cycle_;
  rcs::rt::RtThread rt_;
  rcs::rt::RtSetupReport report_{};
  std::atomic<bool> beating_{true};
  std::atomic<bool> quit_{false};
  std::thread client_;
};

/// One stop. Returns false (with trial.error) if the run was spoiled, e.g. a spurious heartbeat
/// loss before the trigger on a busy machine; the caller retries.
bool run_trial(const Options& o, Trial& trial) {
  ControlConfig control;  // the server defaults: 100 ms heartbeat timeout, 10 rad/s^2 ...
  Rig rig(o, control);
  trial.sched_fifo = rig.report_.sched_fifo;
  JointVector v{};
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    v[j] = kShape[j] * trial.speed * control.velocity_limit[j];
  }
  ControlRequest move;
  move.kind = RequestKind::kMove;
  move.id = 1;
  move.jog.velocity = v;
  move.jog.cruise_s = 20.0;
  if (!rig.cycle_.submit(move)) {
    trial.error = "submit failed";
    return false;
  }
  const bool cruising = Rig::wait_until(
      [&] {
        const auto s = rig.driver_.plant_state();
        for (std::size_t j = 0; j < kNumJoints; ++j) {
          if (std::abs(s.qd[j] - v[j]) > 0.01) {
            return false;
          }
        }
        return rig.cycle_.state() == State::kMoving;
      },
      3s);
  if (!cruising) {
    trial.error = "never reached cruise in Moving";
    return false;
  }
  std::this_thread::sleep_for(50ms);  // steady cruise
  if (rig.cycle_.state() != State::kMoving || rig.cycle_.last_stop().sequence != 0) {
    trial.error = "left Moving before the trigger";
    return false;
  }
  const std::uint64_t overruns_before = rig.rt_.stats().overruns.load();
  if (trial.trigger == "heartbeat") {
    rig.beating_.store(false);
  } else {
    ControlRequest estop;
    estop.kind = RequestKind::kEStop;
    estop.id = 2;
    if (!rig.cycle_.submit(estop)) {
      trial.error = "submit failed";
      return false;
    }
  }
  if (!Rig::wait_until([&] { return rig.cycle_.last_stop().sequence >= 1; }, 3s)) {
    trial.error = "stop never completed";
    return false;
  }
  trial.stop = rig.cycle_.last_stop();
  trial.overruns_during_stop = rig.rt_.stats().overruns.load() - overruns_before;
  const bool expected_kind = trial.trigger == "heartbeat" ? trial.stop.kind == StopKind::kControlled
                                                          : trial.stop.kind == StopKind::kBrake;
  if (!expected_kind || trial.stop.sequence != 1) {
    trial.error = "unexpected stop kind or more than one stop";
    return false;
  }
  if (trial.trigger == "heartbeat") {
    trial.detect_ms = static_cast<double>(trial.stop.trigger_ns - trial.stop.last_heartbeat_ns) * 1e-6;
    trial.predicted.time_s = trial.stop.planned_duration_s;
    for (const double d : trial.stop.planned_distance) {
      trial.predicted.distance_rad = std::max(trial.predicted.distance_rad, d);
    }
  } else {
    trial.predicted = predict_brake(rig.driver_.config(), control, trial.stop.qd_trigger);
  }
  trial.ok = true;
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  try {
    o = parse(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "rcs_bench_stop: %s\n", e.what());
    return 2;
  }
  std::vector<Trial> trials;
  for (const auto& trigger : o.triggers) {
    for (const double speed : o.speeds) {
      for (int rep = 0; rep < o.reps; ++rep) {
        Trial t;
        t.trigger = trigger;
        t.speed = speed;
        t.rep = rep;
        for (t.attempts = 1; t.attempts <= 5; ++t.attempts) {
          Trial attempt = t;
          if (run_trial(o, attempt)) {
            attempt.attempts = t.attempts;
            t = attempt;
            break;
          }
          std::fprintf(stderr, "  retry (%s): %s\n", trigger.c_str(), attempt.error.c_str());
          t.error = attempt.error;
        }
        std::printf("%-9s speed %.2f rep %d: %s time %.1f ms (pred %.1f) distance %.4f rad "
                    "(pred %.4f) peak %.3f rad/s detect %.1f ms\n",
                    trigger.c_str(), speed, rep, t.ok ? "ok  " : "FAIL",
                    t.stop.duration_s() * 1e3, t.predicted.time_s * 1e3,
                    t.stop.max_distance_rad(), t.predicted.distance_rad,
                    t.stop.peak_speed_rad_s(), t.detect_ms);
        std::fflush(stdout);
        trials.push_back(t);
      }
    }
  }

  rcs::bench::JsonWriter json;
  json.field("benchmark", "rcs_bench_stop");
  rcs::bench::write_environment(json);
  const ControlConfig control;
  json.begin_object("config");
  json.field("period_ms", 1.0);
  json.field("heartbeat_timeout_ms", static_cast<double>(control.heartbeat_timeout_ns) * 1e-6);
  json.field("accel_limit_j1_rad_s2", control.accel_limit[0]);
  json.field("velocity_limit_j1_rad_s", control.velocity_limit[0]);
  json.field("brake_tau_limit_j1_nm", control.brake_tau_limit[0]);
  json.field("standstill_velocity_rad_s", control.standstill_velocity);
  json.field("plant_clock", "monotonic");
  json.field("priority", o.priority);
  json.field("cpu", o.cpu);
  json.end_object();
  json.begin_array("trials");
  for (const auto& t : trials) {
    json.begin_object();
    json.field("trigger", t.trigger);
    json.field("speed_fraction", t.speed);
    json.field("rep", t.rep);
    json.field("ok", t.ok);
    json.field("attempts", t.attempts);
    json.field("error", t.ok ? "" : t.error);
    json.field("sched_fifo", t.sched_fifo);
    json.field("cause", rcs::safety::to_string(t.stop.cause));
    json.field("peak_speed_rad_s", t.stop.peak_speed_rad_s());
    json.field("stop_time_ms", t.stop.duration_s() * 1e3);
    json.field("stop_cycles", static_cast<std::int64_t>(t.stop.end_cycle - t.stop.trigger_cycle));
    json.field("stop_distance_rad", t.stop.max_distance_rad());
    json.field("predicted_time_ms", t.predicted.time_s * 1e3);
    json.field("predicted_distance_rad", t.predicted.distance_rad);
    json.field("detect_ms", t.detect_ms);
    json.field("silent_to_standstill_ms",
               t.trigger == "heartbeat"
                   ? static_cast<double>(t.stop.end_ns - t.stop.last_heartbeat_ns) * 1e-6
                   : std::nan(""));
    json.field("overruns_during_stop", t.overruns_during_stop);
    json.end_object();
  }
  json.end_array();
  if (!json.write_file(o.out)) {
    std::fprintf(stderr, "rcs_bench_stop: cannot write %s\n", o.out.c_str());
    return 1;
  }
  for (const auto& t : trials) {
    if (!t.ok) {
      return 1;
    }
  }
  return 0;
}
