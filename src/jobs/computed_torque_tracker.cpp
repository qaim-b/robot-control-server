#include "rcs/jobs/computed_torque_tracker.hpp"

#include <amc/control/joint_controllers.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/model/robot_model.hpp>
#include <amc/trajectory/trajectory.hpp>

namespace rcs::jobs {

struct ComputedTorqueTracker::Impl {
  Impl(const amc::RobotModel& robot, double wn, double zeta)
      : controller(amc::dynamics::DynamicsModel(robot), wn, zeta) {}

  amc::control::ComputedTorqueController controller;
  amc::trajectory::TrajectoryPoint reference;
  amc::JointVector q = amc::JointVector::Zero();
  amc::JointVector qd = amc::JointVector::Zero();
  amc::JointVector tau = amc::JointVector::Zero();
};

ComputedTorqueTracker::ComputedTorqueTracker(const amc::RobotModel& robot, double natural_frequency,
                                             double damping_ratio)
    : impl_(std::make_unique<Impl>(robot, natural_frequency, damping_ratio)) {}

ComputedTorqueTracker::~ComputedTorqueTracker() = default;

void ComputedTorqueTracker::compute(const motion::Setpoint& reference,
                                    const driver::JointState& measured,
                                    driver::JointVector& tau) noexcept {
  Impl& m = *impl_;
  for (std::size_t i = 0; i < driver::kNumJoints; ++i) {
    const auto j = static_cast<Eigen::Index>(i);
    m.reference.q[j] = reference.q[i];
    m.reference.qd[j] = reference.qd[i];
    m.reference.qdd[j] = reference.qdd[i];
    m.q[j] = measured.q[i];
    m.qd[j] = measured.qd[i];
  }
  m.controller.compute(m.reference, m.q, m.qd, m.tau);
  for (std::size_t i = 0; i < driver::kNumJoints; ++i) {
    tau[i] = m.tau[static_cast<Eigen::Index>(i)];
  }
}

void ComputedTorqueTracker::set_payload(const motion::PayloadSpec& payload) noexcept {
  amc::dynamics::DynamicsModel& model = impl_->controller.model();
  if (!(payload.mass > 0.0)) {
    model.clearPayload();
    return;
  }
  amc::dynamics::Payload p;
  p.mass = payload.mass;
  p.com = amc::Vector3(payload.com[0], payload.com[1], payload.com[2]);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      p.inertia_com(r, c) = payload.inertia_com[static_cast<std::size_t>(3 * r + c)];
    }
  }
  model.setPayload(p);
}

double ComputedTorqueTracker::payload_mass() const noexcept {
  return impl_->controller.model().payload().mass;
}

}  // namespace rcs::jobs
