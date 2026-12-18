// The simulated servo drive: what sits between a fieldbus command and the MuJoCo motor torques.
//
// Per joint i, with the drive's nominal inertia I_i (its velocity loop is tuned for this fixed
// value, as on a real drive), velocity-loop bandwidth K and gravity torque g_i:
//
//   velocity mode  tau_i = I_i K (qd_cmd_i - qd_i) + g_i,  |tau_i| <= min(tau_limit_i, tau_max_i)
//   torque mode    tau_i = tau_cmd_i,                      |tau_i| <= min(tau_limit_i, tau_max_i)
//   safe brake     tau_i = I_i K (0 - qd_i) + g_i,         |tau_i| <= min(brake_i, tau_max_i)
//
// The brake is "zero velocity with a torque limit": the drive decelerates the joint with at most
// the brake torque and then holds it against gravity. It is the same law as the server's own
// EStop brake (ControlCycle: zero-velocity command at brake_tau_limit), executed locally by the
// drive when the server is gone.
//
// Gravity compensation g comes from MuJoCo's bias force (qfrc_bias: gravity plus Coriolis and
// centrifugal terms) of the previous step: the simulated drive has a perfect model of the arm, as
// the UR controller has of its own arm. A held item adds the gravity torque of its mass at its
// centre (Plant adds it to the bias), as when the payload is set on the UR controller. Without
// it the item's weight shows up as a steady velocity error of the P-only loop, and the brake lets
// a loaded arm creep down at about 0.01 rad/s. In torque mode no gravity is added: the controller
// owns the whole torque (M5's computed-torque control).
#pragma once

#include <cstdint>

#include "rcs/driver/robot_driver.hpp"
#include "rcs/fieldbus/process_image.hpp"

namespace rcs::plant {

using driver::JointVector;
using driver::kNumJoints;

struct DriveConfig {
  /// Nominal inertia of each joint as seen by its velocity loop, kg·m² (> 0).
  JointVector inertia{2.0, 2.0, 1.0, 0.1, 0.1, 0.05};
  /// Hardware torque limit (the motors' ctrlrange), N·m (>= 0).
  JointVector tau_max{150.0, 150.0, 150.0, 28.0, 28.0, 28.0};
  /// Torque limit of the safe brake, N·m (>= 0). Same default as ControlConfig::brake_tau_limit.
  JointVector brake_tau_limit{75.0, 75.0, 75.0, 14.0, 14.0, 14.0};
  /// Velocity-loop bandwidth, 1/s (> 0; times the physics step must stay < 1).
  double velocity_gain{200.0};
  /// Add the gravity/bias torque in velocity mode and in the brake.
  bool gravity_compensation{true};
};

struct DriveOutput {
  JointVector tau{};
  bool saturated{false};  ///< at least one joint was clamped
};

/// Torque for a command (velocity or torque mode). The caller has checked command_valid().
[[nodiscard]] DriveOutput command_torque(const DriveConfig& drive, const fieldbus::CommandMsg& cmd,
                                         const JointVector& qd, const JointVector& bias) noexcept;

/// Torque of the safe brake.
[[nodiscard]] DriveOutput brake_torque(const DriveConfig& drive, const JointVector& qd,
                                       const JointVector& bias) noexcept;

/// True if the mode is known and every number the drive will use is finite (tau_limit >= 0).
[[nodiscard]] bool command_valid(const fieldbus::CommandMsg& cmd) noexcept;

}  // namespace rcs::plant
