#include "rcs/safety/stop_generator.hpp"

#include <algorithm>
#include <cmath>

namespace rcs::safety {

double synchronized_stop_time(const JointVector& v0, const JointVector& accel_limit) noexcept {
  double t = 0.0;
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const double a = accel_limit[i];
    const double v = std::isfinite(v0[i]) ? std::abs(v0[i]) : 0.0;
    if (a > 0.0 && std::isfinite(a)) {
      t = std::max(t, v / a);
    }
  }
  return t;
}

double StopGenerator::start(const JointVector& q0, const JointVector& v0,
                            const JointVector& accel_limit) noexcept {
  q0_ = q0;
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    v0_[i] = std::isfinite(v0[i]) ? v0[i] : 0.0;
  }
  duration_ = synchronized_stop_time(v0_, accel_limit);
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    accel_[i] = duration_ > 0.0 ? -v0_[i] / duration_ : 0.0;
    q_final_[i] = q0_[i] + 0.5 * v0_[i] * duration_;
  }
  return duration_;
}

void StopGenerator::sample(double t, motion::Setpoint& out) const noexcept {
  if (!(t < duration_)) {  // also catches NaN: hold the final point
    out.q = q_final_;
    out.qd = JointVector{};
    out.qdd = JointVector{};
    return;
  }
  const double tc = std::max(t, 0.0);
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    out.q[i] = q0_[i] + v0_[i] * tc + 0.5 * accel_[i] * tc * tc;
    out.qd[i] = v0_[i] + accel_[i] * tc;
    out.qdd[i] = accel_[i];
  }
}

}  // namespace rcs::safety
