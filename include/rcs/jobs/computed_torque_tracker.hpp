// ComputedTorqueTracker: the torque law the RT thread runs while a job moves the arm (M5).
//
// arm-motion-control's computed-torque controller (amc::control::ComputedTorqueController, M6 of
// amc):
//   tau = RNEA(q, qd, qdd_ref + wn^2 e + 2 zeta wn ed),  e = q_ref - q,  ed = qd_ref - qd
// in the controller's own rigid-body model of the UR5e (amc::dynamics::DynamicsModel). The held
// item is part of that model: set_payload() puts the chunk's payload (mass, centre of mass,
// inertia in the tool frame) on the last link at the grasp and clears it at the release.
//
// Both calls are noexcept and allocation-free (Eigen fixed-size types, amc's RNEA), so they may
// run in the RT thread. Construct and destroy it outside the RT thread.
#pragma once

#include <memory>

#include "rcs/control/control_cycle.hpp"

namespace amc {
class RobotModel;
}

namespace rcs::jobs {

class ComputedTorqueTracker final : public control::TorqueTracker {
 public:
  /// amc's M6 gains: wn = 80 rad/s, zeta = 1. Throws std::invalid_argument on bad gains.
  explicit ComputedTorqueTracker(const amc::RobotModel& robot, double natural_frequency = 80.0,
                                 double damping_ratio = 1.0);
  ~ComputedTorqueTracker() override;
  ComputedTorqueTracker(const ComputedTorqueTracker&) = delete;
  ComputedTorqueTracker& operator=(const ComputedTorqueTracker&) = delete;
  ComputedTorqueTracker(ComputedTorqueTracker&&) = delete;
  ComputedTorqueTracker& operator=(ComputedTorqueTracker&&) = delete;

  void compute(const motion::Setpoint& reference, const driver::JointState& measured,
               driver::JointVector& tau) noexcept override;
  void set_payload(const motion::PayloadSpec& payload) noexcept override;

  /// The payload mass the model carries now, kg (tests).
  [[nodiscard]] double payload_mass() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rcs::jobs
