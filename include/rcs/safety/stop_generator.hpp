// Controlled stop (stop category 2): a synchronised deceleration to zero velocity in joint space.
//
// Given the current position q0, velocity v0 and per-joint acceleration limits a_max, every joint
// decelerates at a constant rate chosen so that all joints reach zero velocity at the same time T:
//
//   T     = max_i |v0_i| / a_max_i          (the "slowest" joint sets the time)
//   a_i   = v0_i / T                         (|a_i| <= a_max_i, with equality for that joint)
//   qd(t) = v0 * (1 - t/T)                   (0 <= t <= T)
//   q(t)  = q0 + v0*t - v0*t^2 / (2T)
//   q(T)  = q0 + v0*T/2                      (stop distance per joint: |v0_i| * T / 2)
//
// Because every joint's velocity is v0 scaled by the same factor (1 - t/T), the velocity vector
// keeps its direction: the arm stops along the straight joint-space line it was moving on, not
// on a path of its own choosing. Without synchronisation each joint would stop after
// |v0_i|/a_max_i and the arm would swerve.
//
// This is the joint-space version. Stopping *along the planned Cartesian/joint path*
// (path-exact stopping: scale down the path parameter's speed and keep following the
// trajectory) is not done yet: the M5 job pipeline streams the trajectory, but a Stop during a
// job still uses this joint-space version. For a motion that is already a straight line in
// joint space (e.g. a jog) the two coincide.
//
// RT-safe: start() and sample() are noexcept, allocation-free and O(joints). sample() evaluates
// the closed form at time t, so there is no integration drift and skipped cycles are harmless.
#pragma once

#include "rcs/motion/setpoint.hpp"

namespace rcs::safety {

using driver::JointVector;
using driver::kNumJoints;

class StopGenerator {
 public:
  /// Plans the stop and returns T, s. `accel_limit` should be > 0 and finite for every joint
  /// (ControlConfig::validate enforces it); a joint whose limit is not does not constrain T and
  /// simply follows the common profile. Non-finite q0/v0 entries are treated as 0 velocity.
  double start(const JointVector& q0, const JointVector& v0,
               const JointVector& accel_limit) noexcept;

  /// Setpoint t seconds after start(). For t >= duration() it holds the final position at rest.
  void sample(double t, motion::Setpoint& out) const noexcept;

  [[nodiscard]] double duration() const noexcept { return duration_; }
  [[nodiscard]] bool finished(double t) const noexcept { return t >= duration_; }
  /// q0 + v0*T/2.
  [[nodiscard]] const JointVector& final_position() const noexcept { return q_final_; }
  /// Constant deceleration of each joint, rad/s² (signed: opposite to v0).
  [[nodiscard]] const JointVector& deceleration() const noexcept { return accel_; }
  [[nodiscard]] const JointVector& start_position() const noexcept { return q0_; }
  [[nodiscard]] const JointVector& start_velocity() const noexcept { return v0_; }

 private:
  JointVector q0_{};
  JointVector v0_{};
  JointVector accel_{};
  JointVector q_final_{};
  double duration_{0.0};
};

/// Stop time of the synchronised stop without building a generator: max_i |v0_i| / a_max_i.
[[nodiscard]] double synchronized_stop_time(const JointVector& v0,
                                            const JointVector& accel_limit) noexcept;

/// The EStop / fault brake: zero velocity setpoint, torque limited to `brake_tau_limit`.
/// Expressed as a normal driver command so it needs nothing special from the drive.
inline void make_brake_command(const JointVector& brake_tau_limit,
                               driver::JointCommand& out) noexcept {
  out.mode = driver::CommandMode::kVelocity;
  out.qd = JointVector{};
  out.tau = JointVector{};
  out.tau_limit = brake_tau_limit;
}

}  // namespace rcs::safety
