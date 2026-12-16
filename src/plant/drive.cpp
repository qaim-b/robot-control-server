#include "rcs/plant/drive.hpp"

#include <algorithm>
#include <cmath>

namespace rcs::plant {
namespace {

// Clamps tau to ±min(limit, tau_max); a non-finite torque becomes 0 (never feed NaN to physics).
double clamp_joint(double tau, double limit, double tau_max, bool& saturated) noexcept {
  const double bound = std::clamp(limit, 0.0, tau_max);
  if (!std::isfinite(tau)) {
    saturated = true;
    return 0.0;
  }
  if (tau > bound) {
    saturated = true;
    return bound;
  }
  if (tau < -bound) {
    saturated = true;
    return -bound;
  }
  return tau;
}

DriveOutput velocity_loop(const DriveConfig& drive, const JointVector& qd_cmd,
                          const JointVector& limit, const JointVector& qd,
                          const JointVector& bias) noexcept {
  DriveOutput out;
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const double gravity = drive.gravity_compensation ? bias[i] : 0.0;
    const double tau = drive.inertia[i] * drive.velocity_gain * (qd_cmd[i] - qd[i]) + gravity;
    out.tau[i] = clamp_joint(tau, limit[i], drive.tau_max[i], out.saturated);
  }
  return out;
}

}  // namespace

DriveOutput command_torque(const DriveConfig& drive, const fieldbus::CommandMsg& cmd,
                           const JointVector& qd, const JointVector& bias) noexcept {
  if (cmd.mode == static_cast<std::uint8_t>(driver::CommandMode::kTorque)) {
    DriveOutput out;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      out.tau[i] = clamp_joint(cmd.tau[i], cmd.tau_limit[i], drive.tau_max[i], out.saturated);
    }
    return out;
  }
  return velocity_loop(drive, cmd.qd, cmd.tau_limit, qd, bias);
}

DriveOutput brake_torque(const DriveConfig& drive, const JointVector& qd,
                         const JointVector& bias) noexcept {
  return velocity_loop(drive, JointVector{}, drive.brake_tau_limit, qd, bias);
}

bool command_valid(const fieldbus::CommandMsg& cmd) noexcept {
  const bool velocity = cmd.mode == static_cast<std::uint8_t>(driver::CommandMode::kVelocity);
  const bool torque = cmd.mode == static_cast<std::uint8_t>(driver::CommandMode::kTorque);
  if (!velocity && !torque) {
    return false;
  }
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    if (!(cmd.tau_limit[i] >= 0.0) || !std::isfinite(cmd.tau_limit[i])) {
      return false;
    }
    if (velocity && !std::isfinite(cmd.qd[i])) {
      return false;
    }
    if (torque && !std::isfinite(cmd.tau[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace rcs::plant
