// Controlled stop: synchronised, within the acceleration limits, along the current direction.
#include "rcs/safety/stop_generator.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rcs/motion/jog.hpp"
#include "rcs/rt/alloc_guard.hpp"

namespace {

using rcs::driver::JointVector;
using rcs::driver::kNumJoints;
using rcs::motion::Setpoint;
using rcs::safety::StopGenerator;

const JointVector kAccel{10.0, 10.0, 10.0, 15.0, 15.0, 15.0};

TEST(StopGenerator, DurationIsSetByTheMostConstrainedJoint) {
  StopGenerator stop;
  const JointVector q0{0.1, -0.2, 0.3, 0.0, 1.0, -1.0};
  const JointVector v0{3.0, -1.0, 0.5, 4.5, 0.0, -0.3};
  // |v|/a: 0.3, 0.1, 0.05, 0.3, 0, 0.02  -> T = 0.3 (joints 0 and 3 both bind)
  EXPECT_DOUBLE_EQ(stop.start(q0, v0, kAccel), 0.3);
  EXPECT_DOUBLE_EQ(stop.duration(), 0.3);
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_LE(std::abs(stop.deceleration()[i]), kAccel[i] + 1e-12) << i;
    EXPECT_NEAR(stop.final_position()[i], q0[i] + 0.5 * v0[i] * 0.3, 1e-12) << i;
  }
  EXPECT_DOUBLE_EQ(std::abs(stop.deceleration()[0]), 10.0);
  EXPECT_DOUBLE_EQ(std::abs(stop.deceleration()[3]), 15.0);
}

TEST(StopGenerator, AllJointsReachZeroTogetherAlongTheStartDirection) {
  StopGenerator stop;
  const JointVector q0{};
  const JointVector v0{3.0, -2.0, 1.0, -0.5, 0.25, 2.5};
  const double t_stop = stop.start(q0, v0, kAccel);
  ASSERT_GT(t_stop, 0.0);
  Setpoint sp;
  for (int k = 0; k <= 100; ++k) {
    const double t = t_stop * k / 100.0;
    stop.sample(t, sp);
    // Velocity is v0 scaled by one common factor (1 - t/T): the direction never changes.
    const double scale = 1.0 - t / t_stop;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      EXPECT_NEAR(sp.qd[i], v0[i] * scale, 1e-9) << "t=" << t << " joint " << i;
      // Position stays on the straight line q0 + s * v0 (s = distance parameter).
      const double s = t - t * t / (2.0 * t_stop);
      EXPECT_NEAR(sp.q[i], q0[i] + v0[i] * s, 1e-9);
    }
  }
  stop.sample(t_stop, sp);
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_EQ(sp.qd[i], 0.0);
    EXPECT_EQ(sp.qdd[i], 0.0);
  }
}

TEST(StopGenerator, VelocityIsContinuousAndDecelerationBounded) {
  StopGenerator stop;
  const JointVector v0{3.14159, -2.5, 1.9, 3.14159, -1.5, 0.94};
  const double t_stop = stop.start(JointVector{}, v0, kAccel);
  Setpoint prev;
  stop.sample(0.0, prev);
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_DOUBLE_EQ(prev.qd[i], v0[i]);  // starts at the current velocity: no jump
  }
  const double dt = 1e-3;
  for (double t = dt; t < t_stop + 0.05; t += dt) {
    Setpoint sp;
    stop.sample(t, sp);
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      EXPECT_LE(std::abs(sp.qd[i] - prev.qd[i]) / dt, kAccel[i] * (1.0 + 1e-9)) << i;
      // Never reverses: velocity keeps the sign of v0 until it is zero.
      EXPECT_GE(sp.qd[i] * v0[i], -1e-12) << i;
    }
    prev = sp;
  }
}

TEST(StopGenerator, StopDistanceMatchesTheClosedForm) {
  // d_i = |v_i| T / 2 with T = max |v_j| / a_j.
  StopGenerator stop;
  const JointVector v0{3.14159, 0.0, 0.0, 0.0, 0.0, 0.0};
  const double t_stop = stop.start(JointVector{}, v0, kAccel);
  EXPECT_NEAR(t_stop, 0.314159, 1e-12);
  EXPECT_NEAR(stop.final_position()[0], 3.14159 * 0.314159 / 2.0, 1e-12);
}

TEST(StopGenerator, AlreadyAtRestFinishesImmediately) {
  StopGenerator stop;
  const JointVector q0{1, 2, 3, 4, 5, 6};
  EXPECT_EQ(stop.start(q0, JointVector{}, kAccel), 0.0);
  EXPECT_TRUE(stop.finished(0.0));
  Setpoint sp;
  stop.sample(0.0, sp);
  EXPECT_EQ(sp.q, q0);
  EXPECT_EQ(sp.qd, JointVector{});
}

TEST(StopGenerator, NonFiniteInputsDoNotPropagate) {
  StopGenerator stop;
  JointVector v0{1.0, std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0};
  const double t_stop = stop.start(JointVector{}, v0, kAccel);
  EXPECT_DOUBLE_EQ(t_stop, 0.1);
  Setpoint sp;
  stop.sample(std::numeric_limits<double>::quiet_NaN(), sp);  // NaN time: hold the end point
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_TRUE(std::isfinite(sp.q[i]));
    EXPECT_EQ(sp.qd[i], 0.0);
  }
}

TEST(StopGenerator, StartAndSampleDoNotAllocate) {
  StopGenerator stop;
  Setpoint sp;
  double sum = 0.0;
  {
    const rcs::rt::ScopedRtFlag rt;
    for (int k = 0; k < 1000; ++k) {
      stop.start(JointVector{}, JointVector{1, 2, 3, 1, 2, 3}, kAccel);
      stop.sample(0.001 * k, sp);
      sum += sp.q[0];
    }
  }
  EXPECT_GT(sum, 0.0);
}

TEST(BrakeCommand, IsZeroVelocityWithTheBrakeTorqueLimit) {
  rcs::driver::JointCommand cmd;
  cmd.mode = rcs::driver::CommandMode::kTorque;
  cmd.qd = JointVector{1, 1, 1, 1, 1, 1};
  cmd.tau = JointVector{5, 5, 5, 5, 5, 5};
  const JointVector brake{75, 75, 75, 14, 14, 14};
  rcs::safety::make_brake_command(brake, cmd);
  EXPECT_EQ(cmd.mode, rcs::driver::CommandMode::kVelocity);
  EXPECT_EQ(cmd.qd, JointVector{});
  EXPECT_EQ(cmd.tau, JointVector{});
  EXPECT_EQ(cmd.tau_limit, brake);
}

// --- Jog profile (the motion source used until M5) ---------------------------------------------

TEST(JogProfile, RampsCruisesAndStopsOnTheClosedForm) {
  rcs::motion::JogProfile jog;
  const JointVector q0{0.5, 0, 0, 0, 0, 0};
  rcs::motion::JogRequest req;
  req.velocity = JointVector{2.0, -1.0, 0, 0, 0, 0};
  req.cruise_s = 1.0;
  const double total = jog.start(q0, req, kAccel);
  EXPECT_DOUBLE_EQ(jog.ramp_time(), 0.2);  // 2.0 / 10
  EXPECT_DOUBLE_EQ(total, 1.4);
  Setpoint sp;
  jog.sample(0.1, sp);
  EXPECT_NEAR(sp.qd[0], 1.0, 1e-12);
  EXPECT_NEAR(sp.qd[1], -0.5, 1e-12);
  jog.sample(0.7, sp);
  EXPECT_NEAR(sp.qd[0], 2.0, 1e-12);
  jog.sample(total, sp);
  EXPECT_EQ(sp.qd[0], 0.0);
  // Travel = v (Ta + C).
  EXPECT_NEAR(sp.q[0], 0.5 + 2.0 * 1.2, 1e-12);
  EXPECT_NEAR(sp.q[1], -1.0 * 1.2, 1e-12);
  // Position is continuous at the phase boundaries.
  Setpoint a;
  Setpoint b;
  for (const double boundary : {0.2, 1.2}) {
    jog.sample(boundary - 1e-9, a);
    jog.sample(boundary + 1e-9, b);
    EXPECT_NEAR(a.q[0], b.q[0], 1e-6);
    EXPECT_NEAR(a.qd[0], b.qd[0], 1e-6);
  }
}

TEST(JogProfile, CheckRejectsBadRequests) {
  using rcs::motion::JogCheck;
  const JointVector limit{3, 3, 3, 3, 3, 3};
  rcs::motion::JogRequest ok{JointVector{1, -1, 0, 0, 0, 3}, 1.0};
  EXPECT_EQ(rcs::motion::check_jog(ok, limit, 10.0), JogCheck::kOk);
  auto over = ok;
  over.velocity[2] = -3.5;
  EXPECT_EQ(rcs::motion::check_jog(over, limit, 10.0), JogCheck::kOverSpeed);
  auto nan = ok;
  nan.velocity[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(rcs::motion::check_jog(nan, limit, 10.0), JogCheck::kNotFinite);
  auto negative = ok;
  negative.cruise_s = -1.0;
  EXPECT_EQ(rcs::motion::check_jog(negative, limit, 10.0), JogCheck::kBadDuration);
  auto too_long = ok;
  too_long.cruise_s = 11.0;
  EXPECT_EQ(rcs::motion::check_jog(too_long, limit, 10.0), JogCheck::kTooLong);
}

}  // namespace
