// A joint-space reference point for one control cycle.
#pragma once

#include "rcs/driver/robot_driver.hpp"

namespace rcs::motion {

using driver::JointVector;
using driver::kNumJoints;

struct Setpoint {
  JointVector q{};    ///< position, rad
  JointVector qd{};   ///< velocity, rad/s
  JointVector qdd{};  ///< acceleration, rad/s²
};

}  // namespace rcs::motion
