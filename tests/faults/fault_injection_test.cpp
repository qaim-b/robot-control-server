// Fault injection on the real-time path: ControlCycle + FakeDriver + BinaryLogger inside a
// 1 kHz RtThread (SCHED_FIFO where permitted), a separate client thread sending heartbeats, and
// faults injected from the test thread. In guard builds (dev, clang-dev, asan, tsan) the RT loop
// runs with the allocation guard armed, so any allocation on the RT path aborts the test.
//
// Each test ends in a documented state and records its measurements as gtest properties
// (bench/safety/run_faults.sh turns the JSON report into docs/results/m6_fault_injection.md).
//
// Faults that need later milestones (kill the plant, flood the API, malformed messages, full job
// queue, planning failure, collision) are listed in docs/notes/M6-safety.md; they are not faked.
#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "rcs/control/control_cycle.hpp"
#include "rcs/driver/fake_driver.hpp"
#include "rcs/obs/binary_logger.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/clock.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::control::ControlConfig;
using rcs::control::ControlRequest;
using rcs::control::FaultCode;
using rcs::control::RequestKind;
using rcs::control::StopKind;
using rcs::control::TransitionRecord;
using rcs::driver::JointVector;
using rcs::driver::kNumJoints;
using rcs::safety::Event;
using rcs::safety::State;

// Every joint at a different fraction of its limit; joint 0 at its full 3.14159 rad/s.
const JointVector kFull{3.14159, -2.51327, 1.88496, 3.14159, -1.5708, 0.942478};
const JointVector kSlow{0.5, -0.4, 0.3, 0.5, -0.5, 0.2};

std::string fmt(double v, int decimals = 3) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.*f", decimals, v);
  return buf;
}

// The system under test: RT thread + control cycle + fake plant + logger + heartbeat client.
class RtRig {
 public:
  explicit RtRig(ControlConfig config = default_config())
      : driver_(plant_config()),
        log_path_(make_log_path()),
        cycle_(config, driver_, registry_, &logger_),
        rt_(rt_config(), [this](const rcs::rt::CycleInfo& info) { return cycle_.step(info); }) {
    rcs::obs::register_timing_metrics(registry_, rt_.stats());
    logger_.register_metrics(registry_);
    logger_.start(log_path_, rcs::control::log_metadata());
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

  ~RtRig() {
    quit_.store(true);
    client_.join();
    rt_.request_stop();
    rt_.join();
    logger_.stop();
    std::remove(log_path_.c_str());
  }

  RtRig(const RtRig&) = delete;
  RtRig& operator=(const RtRig&) = delete;
  RtRig(RtRig&&) = delete;
  RtRig& operator=(RtRig&&) = delete;

  static ControlConfig default_config() {
    ControlConfig c;
    // Generous for a shared, non-RT VM: the client thread is SCHED_OTHER and may be descheduled.
    c.heartbeat_timeout_ns = 200'000'000;
    c.overrun_fault_limit = 5;
    c.recovery_cycles = 100;
    return c;
  }

  bool wait_until(const std::function<bool()>& done, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }
  bool wait_for_state(State s, std::chrono::milliseconds timeout) {
    return wait_until([&] { return cycle_.state() == s; }, timeout);
  }

  bool move(const JointVector& v, double cruise_s) {
    ControlRequest r;
    r.kind = RequestKind::kMove;
    r.id = ++next_id_;
    r.jog.velocity = v;
    r.jog.cruise_s = cruise_s;
    return cycle_.submit(r);
  }
  bool request(RequestKind kind) {
    ControlRequest r;
    r.kind = kind;
    r.id = ++next_id_;
    return cycle_.submit(r);
  }

  /// Accepted transitions seen so far (drains the ring into history_).
  const std::vector<TransitionRecord>& history() {
    TransitionRecord r;
    while (cycle_.poll_transition(r)) {
      history_.push_back(r);
    }
    return history_;
  }
  std::vector<State> states_entered() {
    std::vector<State> out;
    for (const auto& r : history()) {
      if (r.outcome == rcs::safety::Outcome::kAccepted) {
        out.push_back(r.to);
      }
    }
    return out;
  }

  /// Waits until every joint of the plant is at cruise speed.
  bool wait_for_cruise(const JointVector& v) {
    return wait_until(
        [&] {
          const auto s = driver_.plant_state();
          for (std::size_t j = 0; j < kNumJoints; ++j) {
            if (std::abs(s.qd[j] - v[j]) > 0.01) {
              return false;
            }
          }
          return true;
        },
        2s);
  }

  static rcs::rt::RtConfig rt_config() {
    rcs::rt::RtConfig c;
    c.period = 1ms;
    c.priority = 80;  // falls back to SCHED_OTHER with a warning where not permitted (CI)
    c.warmup_cycles = 100;
    c.name = "rcs_fault_rt";
    return c;
  }

  // Real time: the arm keeps moving while the loop is late (an overrun storm, a slow read).
  static rcs::driver::FakeDriverConfig plant_config() {
    rcs::driver::FakeDriverConfig c;
    c.clock = rcs::driver::PlantClock::kMonotonic;
    return c;
  }

  static std::string make_log_path() {
    char path[] = "/tmp/rcs_fault_log_XXXXXX";
    const int fd = mkstemp(path);
    if (fd >= 0) {
      close(fd);
    }
    return path;
  }

  rcs::obs::MetricsRegistry registry_;
  rcs::driver::FakeDriver driver_;
  rcs::obs::BinaryLogger logger_;
  std::string log_path_;
  rcs::control::ControlCycle cycle_;
  rcs::rt::RtThread rt_;
  rcs::rt::RtSetupReport report_{};
  std::atomic<bool> beating_{true};
  std::atomic<bool> quit_{false};
  std::thread client_;
  std::vector<TransitionRecord> history_;
  std::uint64_t next_id_{0};
};

void record_stop(const rcs::control::StopReport& stop) {
  ::testing::Test::RecordProperty("stop_kind",
                                  stop.kind == StopKind::kControlled ? "controlled" : "brake");
  ::testing::Test::RecordProperty("stop_cause", rcs::safety::to_string(stop.cause));
  ::testing::Test::RecordProperty("peak_speed_rad_s", fmt(stop.peak_speed_rad_s()));
  ::testing::Test::RecordProperty("stop_time_ms", fmt(stop.duration_s() * 1e3, 1));
  ::testing::Test::RecordProperty("stop_distance_rad", fmt(stop.max_distance_rad(), 4));
  ::testing::Test::RecordProperty("stop_cycles",
                                  std::to_string(stop.end_cycle - stop.trigger_cycle));
  if (!std::isnan(stop.planned_duration_s)) {
    double planned = 0.0;
    for (const double d : stop.planned_distance) {
      planned = std::max(planned, d);
    }
    ::testing::Test::RecordProperty("planned_time_ms", fmt(stop.planned_duration_s * 1e3, 1));
    ::testing::Test::RecordProperty("planned_distance_rad", fmt(planned, 4));
  }
}

void record_path(RtRig& rig) {
  std::string path = "Idle";
  for (const State s : rig.states_entered()) {
    path += " > ";
    path += rcs::safety::to_string(s);
  }
  ::testing::Test::RecordProperty("state_path", path);
  ::testing::Test::RecordProperty("final_state", rcs::safety::to_string(rig.cycle_.state()));
  ::testing::Test::RecordProperty("rt_sched_fifo", rig.report_.sched_fifo ? "yes" : "no");
  ::testing::Test::RecordProperty("rt_overruns", std::to_string(rig.rt_.stats().overruns.load()));
}

TEST(FaultInjection, HeartbeatLossMidMotionStopsThenIdles) {
  RtRig rig;
  ASSERT_TRUE(rig.move(kFull, 10.0));
  ASSERT_TRUE(rig.wait_for_state(State::kMoving, 1s));
  ASSERT_TRUE(rig.wait_for_cruise(kFull)) << "never reached cruise speed";

  rig.beating_.store(false);  // the client goes silent
  const std::int64_t silent_at = rcs::rt::now_ns();
  const std::int64_t timeout = rig.cycle_.config().heartbeat_timeout_ns;
  ASSERT_TRUE(rig.wait_for_state(State::kStopping, 2s)) << "watchdog did not fire";
  ASSERT_TRUE(rig.wait_for_state(State::kIdle, 3s)) << "stop did not complete";
  ASSERT_TRUE(rig.wait_until([&] { return rig.cycle_.last_stop().sequence == 1; }, 1s));

  const auto stop = rig.cycle_.last_stop();
  record_stop(stop);
  record_path(rig);
  const double detect_ms = static_cast<double>(stop.trigger_ns - stop.last_heartbeat_ns) * 1e-6;
  ::testing::Test::RecordProperty("heartbeat_to_trigger_ms", fmt(detect_ms, 1));
  ::testing::Test::RecordProperty("heartbeat_timeout_ms",
                                  fmt(static_cast<double>(timeout) * 1e-6, 0));

  const auto states = rig.states_entered();
  ASSERT_GE(states.size(), 4U);
  EXPECT_EQ(states[states.size() - 2], State::kStopping);
  EXPECT_EQ(states.back(), State::kIdle);
  EXPECT_EQ(stop.kind, StopKind::kControlled);
  EXPECT_EQ(stop.cause, Event::kHeartbeatLost);
  // Detection: one timeout after the last heartbeat (the loop wakes a few us after its
  // scheduled time, hence the 1 ms slack below the timeout).
  EXPECT_GE(stop.trigger_ns - stop.last_heartbeat_ns, timeout - 1'000'000);
  EXPECT_LE(stop.trigger_ns - stop.last_heartbeat_ns, timeout + 50'000'000);
  EXPECT_LE(stop.last_heartbeat_ns, silent_at);
  // Stop time and distance close to the plan (T = 0.314 s, 0.493 rad on joint 0).
  EXPECT_NEAR(stop.planned_duration_s, 0.314159, 0.01);
  EXPECT_GE(stop.duration_s(), stop.planned_duration_s - 0.005);
  EXPECT_LE(stop.duration_s(), stop.planned_duration_s + 0.050);
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    const double travel = stop.q_end[j] - stop.q_trigger[j];
    EXPECT_NEAR(std::abs(travel), stop.planned_distance[j], 0.05 * stop.planned_distance[j] + 0.01)
        << "joint " << j;
    EXPECT_GT(travel * stop.qd_trigger[j], 0.0) << "joint " << j << " left the stop direction";
  }
  EXPECT_EQ(rig.logger_.dropped(), 0U);
}

TEST(FaultInjection, OverrunStormEndsInFault) {
  RtRig rig;
  ASSERT_TRUE(rig.move(kSlow, 10.0));
  ASSERT_TRUE(rig.wait_for_state(State::kMoving, 1s));
  std::this_thread::sleep_for(200ms);
  const std::uint64_t overruns_before = rig.rt_.stats().overruns.load();
  rig.driver_.inject_read_delay_ns(1'500'000);  // every cycle now takes 1.5 periods
  ASSERT_TRUE(rig.wait_for_state(State::kFault, 2s)) << "no fault after an overrun storm";
  rig.driver_.inject_read_delay_ns(0);
  const std::uint64_t storm = rig.rt_.stats().overruns.load() - overruns_before;
  record_path(rig);
  ::testing::Test::RecordProperty("overruns_during_storm", std::to_string(storm));
  ::testing::Test::RecordProperty("overrun_fault_limit",
                                  std::to_string(rig.cycle_.config().overrun_fault_limit));
  EXPECT_EQ(rig.cycle_.snapshot().fault, FaultCode::kOverrunStorm);
  EXPECT_GE(storm, 5U);
  // The brake is applied.
  EXPECT_EQ(rig.driver_.last_command().tau_limit, rig.cycle_.config().brake_tau_limit);
  EXPECT_NE(rig.registry_.render().find("rcs_faults_total{reason=\"overrun_storm\"} 1\n"),
            std::string::npos);
}

TEST(FaultInjection, DriverReadErrorEndsInFaultAndTheBrakeStopsThePlant) {
  RtRig rig;
  ASSERT_TRUE(rig.move(kFull, 10.0));
  ASSERT_TRUE(rig.wait_for_cruise(kFull));
  rig.driver_.inject_read_error(true);
  ASSERT_TRUE(rig.wait_for_state(State::kFault, 1s));
  EXPECT_EQ(rig.cycle_.snapshot().fault, FaultCode::kDriverRead);
  EXPECT_EQ(rig.driver_.last_command().tau_limit, rig.cycle_.config().brake_tau_limit);
  // We cannot read the plant, but it must stop under the brake command.
  const std::int64_t t0 = rcs::rt::now_ns();
  ASSERT_TRUE(rig.wait_until(
      [&] {
        for (const double v : rig.driver_.plant_state().qd) {
          if (std::abs(v) > 0.01) {
            return false;
          }
        }
        return true;
      },
      2s));
  const double stop_ms = static_cast<double>(rcs::rt::now_ns() - t0) * 1e-6;
  record_path(rig);
  ::testing::Test::RecordProperty("plant_stop_time_upper_bound_ms", fmt(stop_ms, 1));
  // Reset is refused while the link is down.
  ASSERT_TRUE(rig.request(RequestKind::kReset));
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(rig.cycle_.state(), State::kFault);
  rig.driver_.inject_read_error(false);
}

TEST(FaultInjection, ResetFromFaultGoesThroughRecoveringToIdle) {
  RtRig rig;
  ASSERT_TRUE(rig.move(kSlow, 10.0));
  ASSERT_TRUE(rig.wait_for_state(State::kMoving, 1s));
  std::this_thread::sleep_for(200ms);
  rig.driver_.inject_read_error(true);
  ASSERT_TRUE(rig.wait_for_state(State::kFault, 1s));
  std::this_thread::sleep_for(300ms);  // brake to standstill
  rig.driver_.inject_read_error(false);
  std::this_thread::sleep_for(20ms);
  ASSERT_TRUE(rig.request(RequestKind::kReset));
  ASSERT_TRUE(rig.wait_for_state(State::kRecovering, 1s));
  ASSERT_TRUE(rig.wait_for_state(State::kIdle, 2s));
  EXPECT_EQ(rig.cycle_.snapshot().fault, FaultCode::kNone);
  // And the robot can move again.
  ASSERT_TRUE(rig.move(kSlow, 0.2));
  ASSERT_TRUE(rig.wait_for_state(State::kMoving, 1s));
  ASSERT_TRUE(rig.wait_for_state(State::kIdle, 3s));
  record_path(rig);
  const std::vector<State> expected{State::kPlanning,   State::kMoving, State::kFault,
                                    State::kRecovering, State::kIdle,   State::kPlanning,
                                    State::kMoving,     State::kIdle};
  EXPECT_EQ(rig.states_entered(), expected);
}

TEST(FaultInjection, EStopMidMotionBrakesAndResetRecovers) {
  RtRig rig;
  ASSERT_TRUE(rig.move(kFull, 10.0));
  ASSERT_TRUE(rig.wait_for_cruise(kFull));
  ASSERT_TRUE(rig.request(RequestKind::kEStop));
  ASSERT_TRUE(rig.wait_for_state(State::kEStop, 1s));
  ASSERT_TRUE(rig.wait_until([&] { return rig.cycle_.last_stop().sequence == 1; }, 2s));
  const auto stop = rig.cycle_.last_stop();
  record_stop(stop);
  EXPECT_EQ(stop.kind, StopKind::kBrake);
  EXPECT_EQ(stop.cause, Event::kEStopPressed);
  EXPECT_LT(stop.duration_s(), 0.2);
  ASSERT_TRUE(rig.request(RequestKind::kReset));
  ASSERT_TRUE(rig.wait_for_state(State::kIdle, 2s));
  record_path(rig);
  const auto states = rig.states_entered();
  ASSERT_GE(states.size(), 2U);
  EXPECT_EQ(states[states.size() - 2], State::kRecovering);
}

}  // namespace
