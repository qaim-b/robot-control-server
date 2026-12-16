// ControlCycle on simulated time (SimHarness): every path through the safety logic, with exact
// cycle counts. The same paths run on a real 1 kHz RT thread in tests/faults/.
#include "rcs/control/control_cycle.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "rcs/obs/binary_logger.hpp"
#include "rcs/rt/alloc_guard.hpp"
#include "sim_harness.hpp"

namespace {

using rcs::control::ControlConfig;
using rcs::control::FaultCode;
using rcs::control::RequestKind;
using rcs::control::StopKind;
using rcs::driver::JointVector;
using rcs::driver::kNumJoints;
using rcs::safety::Event;
using rcs::safety::Outcome;
using rcs::safety::State;
using rcs::testing::SimHarness;

const JointVector kSlow{0.5, -0.4, 0.3, 0.5, -0.5, 0.2};
// Every joint at a different fraction of its limit; joint 0 at the full 3.14159 rad/s.
const JointVector kFull{3.14159, -2.51327, 1.88496, 3.14159, -1.5708, 0.942478};

bool contains(const std::string& text, const std::string& needle) {
  return text.find(needle) != std::string::npos;
}

TEST(ControlConfig, ValidationRejectsBadValues) {
  ControlConfig c;
  EXPECT_NO_THROW(c.validate());
  c.accel_limit[2] = 0.0;
  EXPECT_THROW(c.validate(), std::invalid_argument);
  c = ControlConfig{};
  c.request_capacity = 48;
  EXPECT_THROW(c.validate(), std::invalid_argument);
  c = ControlConfig{};
  c.heartbeat_timeout_ns = 0;
  EXPECT_THROW(c.validate(), std::invalid_argument);
  c = ControlConfig{};
  c.read_error_limit = 0;
  EXPECT_THROW(c.validate(), std::invalid_argument);
}

TEST(ControlCycle, StartsIdleAndHoldsPosition) {
  rcs::driver::FakeDriverConfig plant;
  plant.q0 = JointVector{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
  SimHarness h({}, plant);
  for (int i = 0; i < 500; ++i) {
    h.step();
  }
  EXPECT_EQ(h.cycle.state(), State::kIdle);
  const auto snap = h.cycle.snapshot();
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(snap.q[j], plant.q0[j], 1e-12);
    EXPECT_EQ(snap.q_ref[j], plant.q0[j]);
  }
  EXPECT_TRUE(h.drain().empty());
}

TEST(ControlCycle, MoveRunsTheJogAndReturnsToIdle) {
  SimHarness h;
  ASSERT_TRUE(h.submit_move(kSlow, 0.5, 7));
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  ASSERT_TRUE(h.run_until_state(State::kIdle, 3000));
  const auto records = h.drain();
  ASSERT_EQ(records.size(), 3U);
  EXPECT_EQ(records[0].event, Event::kMoveRequested);
  EXPECT_EQ(records[0].request_id, 7U);
  EXPECT_EQ(records[1].event, Event::kPlanReady);
  EXPECT_EQ(records[2].event, Event::kMotionDone);
  // Travel = v (Ta + C); Ta = max |v_i| / a_i = 0.05 s.
  const auto snap = h.cycle.snapshot();
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(snap.q[j], kSlow[j] * 0.55, 2e-3) << j;
  }
  EXPECT_EQ(h.cycle.last_stop().sequence, 0U);  // a finished motion is not a stop
}

TEST(ControlCycle, TrackingErrorStaysSmallAtFullSpeed) {
  SimHarness h;
  ASSERT_TRUE(h.submit_move(kFull, 0.5));
  double worst = 0.0;
  ASSERT_TRUE(h.run_until(
      [&] {
        const auto s = h.cycle.snapshot();
        for (std::size_t j = 0; j < kNumJoints; ++j) {
          worst = std::max(worst, std::abs(s.q_ref[j] - s.q[j]));
        }
        return h.k > 10 && h.cycle.state() == State::kIdle;
      },
      3000));
  // Velocity feed-forward + acceleration feed-forward leave only the one-cycle transport delay.
  EXPECT_LT(worst, 0.01) << "worst tracking error " << worst << " rad";
}

TEST(ControlCycle, HeartbeatLossMidMotionStopsThenIdles) {
  ControlConfig config;
  config.heartbeat_timeout_ns = 100'000'000;
  SimHarness h(config);
  ASSERT_TRUE(h.submit_move(kFull, 5.0));
  // Beat for 600 ms (ramp 0.314 s, then cruise), then go silent.
  for (int i = 0; i < 600; ++i) {
    h.beat();
    h.step();
  }
  ASSERT_EQ(h.cycle.state(), State::kMoving);
  const std::int64_t last_beat = h.now() - SimHarness::kPeriod;
  const auto cruise = h.cycle.snapshot();
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    ASSERT_NEAR(cruise.qd[j], kFull[j], 1e-3) << "not at cruise speed, joint " << j;
  }
  ASSERT_TRUE(h.run_until_state(State::kStopping, 200, /*beat_each=*/false));
  // Detected in the first cycle whose wake time is past last_beat + timeout.
  const std::int64_t detect = h.now() - SimHarness::kPeriod;
  EXPECT_GT(detect + SimHarness::kWakeLatency, last_beat + config.heartbeat_timeout_ns);
  EXPECT_LE(detect, last_beat + config.heartbeat_timeout_ns + SimHarness::kPeriod);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 2000, false));

  const auto states = h.states_entered();
  ASSERT_EQ(states.size(), 4U);
  EXPECT_EQ(states[2], State::kStopping);
  EXPECT_EQ(states[3], State::kIdle);

  const auto stop = h.cycle.last_stop();
  ASSERT_EQ(stop.sequence, 1U);
  EXPECT_EQ(stop.kind, StopKind::kControlled);
  EXPECT_EQ(stop.cause, Event::kHeartbeatLost);
  EXPECT_EQ(stop.last_heartbeat_ns, last_beat);
  // Planned: T = max |v_i| / a_i = 3.14159 / 10 = 0.314 s; distance |v_i| T / 2.
  EXPECT_NEAR(stop.planned_duration_s, 0.314159, 2e-3);
  EXPECT_GE(stop.duration_s(), stop.planned_duration_s - 0.002);
  EXPECT_LE(stop.duration_s(), stop.planned_duration_s + 0.010);
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    const double travel = stop.q_end[j] - stop.q_trigger[j];
    EXPECT_NEAR(std::abs(travel), stop.planned_distance[j], 0.01) << j;
    // Stopped along the direction it was moving: travel has the sign of the trigger velocity.
    EXPECT_GT(travel * stop.qd_trigger[j], 0.0) << j;
  }
  EXPECT_NEAR(stop.max_distance_rad(), 3.14159 * 0.314159 / 2.0, 0.01);
  const std::string text = h.registry.render();
  EXPECT_TRUE(contains(text, "rcs_heartbeat_losses_total 1\n"));
  EXPECT_TRUE(contains(text, "rcs_stops_total{kind=\"controlled\"} 1\n"));
}

TEST(ControlCycle, StopRequestDuringMotionIsAControlledStop) {
  SimHarness h;
  ASSERT_TRUE(h.submit_move(kSlow, 5.0));
  ASSERT_TRUE(h.run_until([&] { return h.k >= 300; }, 300));
  ASSERT_TRUE(h.submit(RequestKind::kStop));
  h.beat();
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kStopping);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 1000));
  EXPECT_EQ(h.cycle.last_stop().cause, Event::kStopRequested);
}

TEST(ControlCycle, InvalidMoveIsRefusedInPlanning) {
  SimHarness h;
  JointVector too_fast = kSlow;
  too_fast[1] = -4.0;  // limit 3.14159
  ASSERT_TRUE(h.submit_move(too_fast, 1.0));
  h.beat();
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kIdle);
  const auto records = h.drain();
  ASSERT_EQ(records.size(), 2U);
  EXPECT_EQ(records[0].to, State::kPlanning);
  EXPECT_EQ(records[1].event, Event::kPlanFailed);
  EXPECT_EQ(records[1].to, State::kIdle);
}

TEST(ControlCycle, MoveWhileMovingIsRejectedAndTheRunningPlanKept) {
  SimHarness h;
  ASSERT_TRUE(h.submit_move(kSlow, 1.0));
  ASSERT_TRUE(h.run_until([&] { return h.k >= 100; }, 100));
  h.drain();
  JointVector other = kSlow;
  other[0] = -1.0;
  ASSERT_TRUE(h.submit_move(other, 1.0, 99));
  h.beat();
  h.step();
  const auto records = h.drain();
  ASSERT_EQ(records.size(), 1U);
  EXPECT_EQ(records[0].request_id, 99U);
  EXPECT_EQ(records[0].outcome, Outcome::kNotAllowed);
  EXPECT_EQ(h.cycle.state(), State::kMoving);
  EXPECT_GT(h.cycle.snapshot().qd_ref[0], 0.0);  // still the original +0.5 rad/s jog
}

TEST(ControlCycle, EStopBrakesAndResetRecoversThroughRecovering) {
  ControlConfig config;
  config.recovery_cycles = 50;
  SimHarness h(config);
  ASSERT_TRUE(h.submit_move(kFull, 5.0));
  ASSERT_TRUE(h.run_until([&] { return h.k >= 600; }, 600));
  ASSERT_TRUE(h.submit(RequestKind::kEStop));
  h.beat();
  h.step();
  ASSERT_EQ(h.cycle.state(), State::kEStop);
  // The brake: zero velocity at the brake torque limit.
  const auto cmd = h.driver.last_command();
  EXPECT_EQ(cmd.mode, rcs::driver::CommandMode::kVelocity);
  EXPECT_EQ(cmd.qd, JointVector{});
  EXPECT_EQ(cmd.tau_limit, config.brake_tau_limit);
  // Reset while still braking is refused by the standstill guard.
  ASSERT_TRUE(h.submit(RequestKind::kReset));
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kEStop);
  bool guard_failed = false;
  for (const auto& r : h.drain()) {
    guard_failed |= r.event == Event::kReset && r.outcome == Outcome::kGuardFailed;
  }
  EXPECT_TRUE(guard_failed);
  // Wait for standstill (the brake stop is measured), then reset.
  ASSERT_TRUE(h.run_until([&] { return h.cycle.last_stop().sequence == 1; }, 1000, false));
  const auto stop = h.cycle.last_stop();
  EXPECT_EQ(stop.kind, StopKind::kBrake);
  EXPECT_EQ(stop.cause, Event::kEStopPressed);
  EXPECT_LT(stop.duration_s(), 0.2);
  EXPECT_TRUE(std::isnan(stop.planned_duration_s));
  ASSERT_TRUE(h.submit(RequestKind::kReset));
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kRecovering);
  for (int i = 0; i < 48; ++i) {
    h.step();
  }
  EXPECT_EQ(h.cycle.state(), State::kRecovering);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 5, false));
  // Can move again.
  ASSERT_TRUE(h.submit_move(kSlow, 0.1));
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
}

TEST(ControlCycle, DriverReadErrorFaultsAndBrakes) {
  SimHarness h;
  ASSERT_TRUE(h.submit_move(kSlow, 5.0));
  ASSERT_TRUE(h.run_until([&] { return h.k >= 200; }, 200));
  h.driver.inject_read_error(true);
  h.beat();
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kFault);
  EXPECT_EQ(h.cycle.snapshot().fault, FaultCode::kDriverRead);
  EXPECT_EQ(h.driver.last_command().tau_limit, ControlConfig{}.brake_tau_limit);
  // Reset is refused while the link is down (driver_ok guard).
  ASSERT_TRUE(h.submit(RequestKind::kReset));
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kFault);
  // The plant really stops under the brake even though we cannot read it.
  for (int i = 0; i < 300; ++i) {
    h.step();
  }
  for (const double v : h.driver.plant_state().qd) {
    EXPECT_LT(std::abs(v), 1e-3);
  }
  h.driver.inject_read_error(false);
  h.step();
  ASSERT_TRUE(h.submit(RequestKind::kReset));
  ASSERT_TRUE(h.run_until_state(State::kIdle, 200, false));
  EXPECT_EQ(h.cycle.snapshot().fault, FaultCode::kNone);
  const std::string text = h.registry.render();
  EXPECT_TRUE(contains(text, "rcs_faults_total{reason=\"driver_read\"} 1\n"));
}

TEST(ControlCycle, DriverWriteErrorFaults) {
  SimHarness h;
  h.step();
  h.driver.inject_write_error(true);
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kFault);
  EXPECT_EQ(h.cycle.snapshot().fault, FaultCode::kDriverWrite);
}

TEST(ControlCycle, OverrunStormFaultsAtExactlyTheLimit) {
  ControlConfig config;
  config.overrun_fault_limit = 5;
  SimHarness h(config);
  for (int i = 0; i < 100; ++i) {
    h.step(i % 2 == 0);  // isolated overruns are tolerated
  }
  EXPECT_EQ(h.cycle.state(), State::kIdle);
  for (int i = 0; i < 4; ++i) {
    h.step(true);
  }
  EXPECT_EQ(h.cycle.state(), State::kIdle);
  h.step(true);
  EXPECT_EQ(h.cycle.state(), State::kFault);
  EXPECT_EQ(h.cycle.snapshot().fault, FaultCode::kOverrunStorm);
  for (int i = 0; i < 50; ++i) {
    h.step(true);  // the same storm is one fault
  }
  EXPECT_TRUE(contains(h.registry.render(), "rcs_faults_total{reason=\"overrun_storm\"} 1\n"));
}

TEST(ControlCycle, EStopWinsOverEverything) {
  for (const State target : {State::kIdle, State::kMoving, State::kStopping, State::kFault}) {
    SimHarness h;
    if (target != State::kIdle) {
      ASSERT_TRUE(h.submit_move(kSlow, 5.0));
      ASSERT_TRUE(h.run_until([&] { return h.k >= 200; }, 200));
    }
    if (target == State::kStopping) {
      ASSERT_TRUE(h.submit(RequestKind::kStop));
    }
    if (target == State::kFault) {
      h.driver.inject_write_error(true);
    }
    h.beat();
    h.step();
    ASSERT_EQ(h.cycle.state(), target);
    ASSERT_TRUE(h.submit(RequestKind::kEStop));
    h.step();
    EXPECT_EQ(h.cycle.state(), State::kEStop) << rcs::safety::to_string(target);
  }
}

TEST(ControlCycle, RequestRingFullIsRefusedAndCounted) {
  ControlConfig config;
  config.request_capacity = 4;
  SimHarness h(config);
  int accepted = 0;
  for (int i = 0; i < 6; ++i) {
    accepted += h.submit(RequestKind::kStop) ? 1 : 0;
  }
  EXPECT_EQ(accepted, 4);
  EXPECT_TRUE(contains(h.registry.render(), "rcs_requests_dropped_total 2\n"));
}

TEST(ControlCycle, MetricsFollowTheState) {
  SimHarness h;
  ASSERT_TRUE(h.submit_move(kSlow, 1.0));
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  const std::string text = h.registry.render();
  EXPECT_TRUE(contains(text, "rcs_state{state=\"Moving\"} 1\n"));
  EXPECT_TRUE(contains(text, "rcs_state{state=\"Idle\"} 0\n"));
  EXPECT_TRUE(contains(text, "rcs_state_code 2\n"));
  EXPECT_TRUE(contains(text, "rcs_state_transitions_total 2\n"));
  EXPECT_TRUE(contains(text, "rcs_requests_total{kind=\"move\"} 1\n"));
}

TEST(ControlCycle, WholeCycleWithLoggingDoesNotAllocate) {
  // Every path the RT thread can take (motion, stop, estop, fault, recovery, logging, metrics)
  // with the allocation guard armed around step(). In release builds the guard is compiled out
  // and this only checks the scenario runs.
  char path[] = "/tmp/rcs_cc_alloc_XXXXXX";
  const int fd = mkstemp(path);
  ASSERT_GE(fd, 0);
  close(fd);
  rcs::obs::BinaryLogger logger;
  logger.start(path, rcs::control::log_metadata());
  ControlConfig config;
  config.recovery_cycles = 10;
  SimHarness h(config, {}, &logger);
  auto rt_steps = [&](int n, bool overran = false) {
    const rcs::rt::ScopedRtFlag rt;
    for (int i = 0; i < n; ++i) {
      h.beat();
      h.step(overran);
    }
  };
  ASSERT_TRUE(h.submit_move(kFull, 1.0));
  rt_steps(400);  // plan + accelerate + cruise
  ASSERT_TRUE(h.submit(RequestKind::kStop));
  rt_steps(500);  // controlled stop -> Idle
  ASSERT_TRUE(h.submit_move(kSlow, 1.0));
  rt_steps(100);
  ASSERT_TRUE(h.submit(RequestKind::kEStop));
  rt_steps(300);  // brake
  ASSERT_TRUE(h.submit(RequestKind::kReset));
  rt_steps(50);        // recovering -> idle
  rt_steps(10, true);  // overrun storm -> fault
  h.driver.inject_read_error(true);
  rt_steps(5);
  h.driver.inject_read_error(false);
  logger.stop();
  EXPECT_EQ(logger.dropped(), 0U);
  EXPECT_EQ(logger.written(), h.k);
  EXPECT_EQ(h.cycle.state(), State::kFault);
  std::remove(path);
}

}  // namespace
