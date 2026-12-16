#include "rcs/motion/jog.hpp"

#include <algorithm>
#include <cmath>

#include "rcs/safety/stop_generator.hpp"

namespace rcs::motion {

JogCheck check_jog(const JogRequest& request, const JointVector& velocity_limit,
                   double max_cruise_s) noexcept {
  if (!std::isfinite(request.cruise_s)) {
    return JogCheck::kNotFinite;
  }
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    if (!std::isfinite(request.velocity[i])) {
      return JogCheck::kNotFinite;
    }
  }
  if (request.cruise_s < 0.0) {
    return JogCheck::kBadDuration;
  }
  if (request.cruise_s > max_cruise_s) {
    return JogCheck::kTooLong;
  }
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    if (std::abs(request.velocity[i]) > velocity_limit[i]) {
      return JogCheck::kOverSpeed;
    }
  }
  return JogCheck::kOk;
}

const char* to_string(JogCheck check) noexcept {
  switch (check) {
    case JogCheck::kOk:
      return "ok";
    case JogCheck::kNotFinite:
      return "not_finite";
    case JogCheck::kOverSpeed:
      return "over_speed";
    case JogCheck::kBadDuration:
      return "bad_duration";
    case JogCheck::kTooLong:
      return "too_long";
  }
  return "unknown";
}

double JogProfile::start(const JointVector& q0, const JogRequest& request,
                         const JointVector& accel_limit) noexcept {
  q0_ = q0;
  v_ = request.velocity;
  cruise_ = std::max(request.cruise_s, 0.0);
  ramp_ = safety::synchronized_stop_time(v_, accel_limit);
  return duration();
}

void JogProfile::sample(double t, Setpoint& out) const noexcept {
  const double ta = ramp_;
  const double c = cruise_;
  const double tc = std::max(t, 0.0);
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const double v = v_[i];
    const double a = ta > 0.0 ? v / ta : 0.0;
    if (tc < ta) {
      out.q[i] = q0_[i] + 0.5 * a * tc * tc;
      out.qd[i] = a * tc;
      out.qdd[i] = a;
    } else if (tc < ta + c) {
      out.q[i] = q0_[i] + 0.5 * v * ta + v * (tc - ta);
      out.qd[i] = v;
      out.qdd[i] = 0.0;
    } else if (tc < 2.0 * ta + c) {
      const double u = tc - ta - c;
      out.q[i] = q0_[i] + 0.5 * v * ta + v * c + v * u - 0.5 * a * u * u;
      out.qd[i] = v - a * u;
      out.qdd[i] = -a;
    } else {
      out.q[i] = q0_[i] + v * (ta + c);
      out.qd[i] = 0.0;
      out.qdd[i] = 0.0;
    }
  }
}

}  // namespace rcs::motion
