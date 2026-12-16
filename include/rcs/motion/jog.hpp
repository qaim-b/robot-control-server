// JogProfile: a joint-space jog used as the motion source until the M5 job pipeline streams
// planned trajectories.
//
// A jog is "move every joint at velocity v for a while": a synchronised ramp up from rest to v,
// a cruise, and a synchronised ramp down to rest. The ramps use the same rule as the controlled
// stop (rcs/safety/stop_generator.hpp): all joints accelerate together in time
//   Ta = max_i |v_i| / a_max_i,
// so the motion is a straight line in joint space. Closed form, evaluated at any t:
//   accelerate  0 <= t < Ta:            qd = v t/Ta,          q = q0 + v t^2/(2 Ta)
//   cruise      Ta <= t < Ta+C:          qd = v,               q = q0 + v Ta/2 + v (t - Ta)
//   decelerate  Ta+C <= t < 2Ta+C:       u = t-Ta-C, qd = v (1 - u/Ta),
//                                        q = q0 + v Ta/2 + v C + v u - v u^2/(2 Ta)
//   done        t >= 2Ta+C:              q = q0 + v (Ta + C), qd = 0
// RT-safe: noexcept, no allocation.
#pragma once

#include <cstdint>

#include "rcs/motion/setpoint.hpp"

namespace rcs::motion {

/// What a client asks for.
struct JogRequest {
  JointVector velocity{};  ///< cruise velocity, rad/s
  double cruise_s{0.0};    ///< time at cruise velocity, s (>= 0)
};

enum class JogCheck : std::uint8_t {
  kOk = 0,
  kNotFinite,    ///< NaN or infinity in the request
  kOverSpeed,    ///< |v_i| above the joint's velocity limit
  kBadDuration,  ///< negative cruise time
  kTooLong,      ///< cruise time above the allowed maximum
};

/// Validates a request against the joint velocity limits (the "planning" step for a jog).
[[nodiscard]] JogCheck check_jog(const JogRequest& request, const JointVector& velocity_limit,
                                 double max_cruise_s) noexcept;
[[nodiscard]] const char* to_string(JogCheck check) noexcept;

class JogProfile {
 public:
  /// Plans the jog from rest at q0. Call check_jog() first. Returns the total duration, s.
  double start(const JointVector& q0, const JogRequest& request,
               const JointVector& accel_limit) noexcept;

  void sample(double t, Setpoint& out) const noexcept;

  [[nodiscard]] double ramp_time() const noexcept { return ramp_; }
  [[nodiscard]] double duration() const noexcept { return 2.0 * ramp_ + cruise_; }
  [[nodiscard]] bool finished(double t) const noexcept { return t >= duration(); }
  [[nodiscard]] const JointVector& velocity() const noexcept { return v_; }

 private:
  JointVector q0_{};
  JointVector v_{};
  double ramp_{0.0};
  double cruise_{0.0};
};

}  // namespace rcs::motion
