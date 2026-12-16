// FakeDriver: double-integrator physics in both command modes, torque limiting, fault injection.
#include "rcs/driver/fake_driver.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <thread>

#include "rcs/rt/alloc_guard.hpp"
#include "rcs/rt/clock.hpp"

namespace {

using rcs::driver::CommandMode;
using rcs::driver::DriverResult;
using rcs::driver::FakeDriver;
using rcs::driver::FakeDriverConfig;
using rcs::driver::JointCommand;
using rcs::driver::JointState;
using rcs::driver::JointVector;
using rcs::driver::kNumJoints;

JointCommand torque_command(const JointVector& tau, const JointVector& limit) {
  JointCommand c;
  c.mode = CommandMode::kTorque;
  c.tau = tau;
  c.tau_limit = limit;
  return c;
}

TEST(FakeDriver, ConfigValidation) {
  FakeDriverConfig c;
  c.dt_s = 0.0;
  EXPECT_THROW(FakeDriver{c}, std::invalid_argument);
  c = FakeDriverConfig{};
  c.inertia[3] = 0.0;
  EXPECT_THROW(FakeDriver{c}, std::invalid_argument);
  c = FakeDriverConfig{};
  c.velocity_gain = 2000.0;  // gain * dt >= 1 would be unstable
  EXPECT_THROW(FakeDriver{c}, std::invalid_argument);
}

TEST(FakeDriver, StartsAtRestAtQ0AndStaysThereWithoutACommand) {
  FakeDriverConfig c;
  c.q0 = JointVector{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  FakeDriver d(c);
  JointState s;
  for (int i = 0; i < 100; ++i) {
    ASSERT_EQ(d.read(s), DriverResult::kOk);
  }
  EXPECT_EQ(s.q, c.q0);
  EXPECT_EQ(s.qd, JointVector{});
  EXPECT_EQ(s.seq, 100U);
}

TEST(FakeDriver, TorqueModeIsADoubleIntegrator) {
  FakeDriverConfig c;
  FakeDriver d(c);
  const JointVector tau{2.0, 2.0, 1.0, 0.1, 0.1, 0.05};  // = inertia: 1 rad/s^2 on every joint
  ASSERT_EQ(d.write(torque_command(tau, c.tau_max)), DriverResult::kOk);
  JointState s;
  const int steps = 1000;  // 1 s
  for (int i = 0; i < steps; ++i) {
    ASSERT_EQ(d.read(s), DriverResult::kOk);
  }
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(s.qd[j], 1.0, 1e-9) << j;
    // Semi-implicit Euler: q = a dt^2 N(N+1)/2 = 0.5005 for N = 1000, dt = 1 ms.
    EXPECT_NEAR(s.q[j], 0.5005, 1e-9) << j;
    EXPECT_NEAR(s.tau[j], tau[j], 1e-12) << j;
  }
}

TEST(FakeDriver, TorqueIsClampedToTheCommandLimitAndTheHardwareLimit) {
  FakeDriverConfig c;
  FakeDriver d(c);
  JointVector limit{10.0, 1000.0, 0.0, 5.0, 5.0, 5.0};
  ASSERT_EQ(d.write(torque_command(JointVector{100, 1000, 100, -100, 1, -1}, limit)),
            DriverResult::kOk);
  JointState s;
  ASSERT_EQ(d.read(s), DriverResult::kOk);
  EXPECT_DOUBLE_EQ(s.tau[0], 10.0);   // command limit
  EXPECT_DOUBLE_EQ(s.tau[1], 150.0);  // hardware limit (tau_max)
  EXPECT_DOUBLE_EQ(s.tau[2], 0.0);    // zero limit: no torque at all
  EXPECT_DOUBLE_EQ(s.tau[3], -5.0);
  EXPECT_DOUBLE_EQ(s.tau[4], 1.0);
  EXPECT_DOUBLE_EQ(s.tau[5], -1.0);
}

TEST(FakeDriver, VelocityModeConvergesToTheSetpoint) {
  FakeDriverConfig c;
  FakeDriver d(c);
  JointCommand cmd;
  cmd.mode = CommandMode::kVelocity;
  cmd.qd = JointVector{1.0, -0.5, 0.25, 2.0, -2.0, 0.0};
  cmd.tau_limit = c.tau_max;
  ASSERT_EQ(d.write(cmd), DriverResult::kOk);
  JointState s;
  for (int i = 0; i < 200; ++i) {
    ASSERT_EQ(d.read(s), DriverResult::kOk);
  }
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(s.qd[j], cmd.qd[j], 1e-6) << j;
  }
}

TEST(FakeDriver, BrakeDeceleratesAtTheTorqueLimitThenSettles) {
  FakeDriverConfig c;
  FakeDriver d(c);
  // Spin joint 0 up to 3 rad/s, then brake with 75 N*m: 75 / 2 kg*m^2 = 37.5 rad/s^2.
  JointCommand cmd;
  cmd.qd = JointVector{3.0, 0, 0, 0, 0, 0};
  cmd.tau_limit = c.tau_max;
  ASSERT_EQ(d.write(cmd), DriverResult::kOk);
  JointState s;
  for (int i = 0; i < 300; ++i) {
    ASSERT_EQ(d.read(s), DriverResult::kOk);
  }
  ASSERT_NEAR(s.qd[0], 3.0, 1e-6);
  JointCommand brake;
  brake.qd = JointVector{};
  brake.tau_limit = JointVector{75, 75, 75, 14, 14, 14};
  ASSERT_EQ(d.write(brake), DriverResult::kOk);
  ASSERT_EQ(d.read(s), DriverResult::kOk);
  EXPECT_NEAR(s.tau[0], -75.0, 1e-9);  // saturated: constant deceleration
  int steps = 1;
  while (std::abs(s.qd[0]) > 0.01 && steps < 1000) {
    ASSERT_EQ(d.read(s), DriverResult::kOk);
    ++steps;
  }
  // 3 / 37.5 = 80 ms at the limit, then the unsaturated velocity loop (5 ms time constant).
  EXPECT_GT(steps, 80);
  EXPECT_LT(steps, 110);
}

TEST(FakeDriver, InjectedReadErrorKeepsTheOutputButThePlantMoves) {
  FakeDriver d;
  JointCommand cmd;
  cmd.qd = JointVector{1, 1, 1, 1, 1, 1};
  cmd.tau_limit = d.config().tau_max;
  ASSERT_EQ(d.write(cmd), DriverResult::kOk);
  JointState s;
  ASSERT_EQ(d.read(s), DriverResult::kOk);
  const JointState before = s;
  d.inject_read_error(true);
  EXPECT_EQ(d.read(s), DriverResult::kReadFailed);
  EXPECT_EQ(s.seq, before.seq);  // untouched
  EXPECT_GT(d.plant_state().seq, before.seq);
  EXPECT_EQ(d.status().last_read, DriverResult::kReadFailed);
  EXPECT_FALSE(d.status().ok());
  EXPECT_EQ(d.status().read_errors, 1U);
  d.inject_read_error(false);
  EXPECT_EQ(d.read(s), DriverResult::kOk);
  EXPECT_TRUE(d.status().ok());
}

TEST(FakeDriver, InjectedWriteErrorKeepsThePreviousCommand) {
  FakeDriver d;
  JointCommand first;
  first.qd = JointVector{1, 0, 0, 0, 0, 0};
  first.tau_limit = d.config().tau_max;
  ASSERT_EQ(d.write(first), DriverResult::kOk);
  d.inject_write_error(true);
  JointCommand second = first;
  second.qd[0] = -1.0;
  EXPECT_EQ(d.write(second), DriverResult::kWriteFailed);
  EXPECT_EQ(d.last_command().qd[0], 1.0);
  EXPECT_EQ(d.status().write_errors, 1U);
}

TEST(FakeDriver, InjectedReadDelayBusyWaits) {
  FakeDriver d;
  d.inject_read_delay_ns(2'000'000);
  JointState s;
  const std::int64_t t0 = rcs::rt::now_ns();
  ASSERT_EQ(d.read(s), DriverResult::kOk);
  EXPECT_GE(rcs::rt::now_ns() - t0, 2'000'000);
}

TEST(FakeDriver, MonotonicClockFollowsRealElapsedTime) {
  FakeDriverConfig c;
  c.clock = rcs::driver::PlantClock::kMonotonic;
  FakeDriver d(c);
  const JointVector tau{2.0, 2.0, 1.0, 0.1, 0.1, 0.05};  // 1 rad/s^2 on every joint
  ASSERT_EQ(d.write(torque_command(tau, c.tau_max)), DriverResult::kOk);
  JointState s;
  ASSERT_EQ(d.read(s), DriverResult::kOk);  // first read: one 1 ms step
  const std::int64_t t0 = s.stamp_ns;
  const double v0 = s.qd[0];
  std::this_thread::sleep_for(std::chrono::milliseconds(30));  // a "stalled" loop
  ASSERT_EQ(d.read(s), DriverResult::kOk);
  const double elapsed = static_cast<double>(s.stamp_ns - t0) * 1e-9;
  EXPECT_GE(elapsed, 0.030);
  // The arm kept accelerating for the whole gap, not for one step.
  EXPECT_NEAR(s.qd[0] - v0, elapsed * 1.0, 1e-9);
  EXPECT_EQ(s.seq, 2U);
}

TEST(FakeDriver, ReadAndWriteDoNotAllocate) {
  FakeDriver d;
  JointState s;
  JointCommand cmd;
  cmd.qd = JointVector{0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
  cmd.tau_limit = d.config().tau_max;
  {
    const rcs::rt::ScopedRtFlag rt;
    for (int i = 0; i < 1000; ++i) {
      (void)d.write(cmd);
      (void)d.read(s);
      (void)d.status();
    }
  }
  EXPECT_GT(s.q[0], 0.0);
}

}  // namespace
