#include "rcs/bridge/kinematics.hpp"

#include <cmath>

namespace rcs::bridge {

namespace {

// One body of arm-motion-control/models/ur5e_torque.xml: its pose in the parent body (MuJoCo
// pos and quat w x y z, normalised as MuJoCo does) and the hinge joint at its origin.
struct BodySpec {
  double pos[3];
  double quat[4];  // w x y z, not yet normalised (as written in the XML)
  int joint;       // index into q, or -1 for a body welded to its parent
  double axis[3];
};

// Parent of body i is body i-1; the first one's parent is "base".
constexpr BodySpec kChain[Ur5eKinematics::kNumBodies] = {
    // shoulder_link: pos="0 0 0.163", joint shoulder_pan_joint axis="0 0 1"
    {{0.0, 0.0, 0.163}, {1, 0, 0, 0}, 0, {0, 0, 1}},
    // upper_arm_link: pos="0 0.138 0" quat="1 0 1 0", joint shoulder_lift_joint (class axis y)
    {{0.0, 0.138, 0.0}, {1, 0, 1, 0}, 1, {0, 1, 0}},
    // forearm_link: pos="0 -0.131 0.425", joint elbow_joint
    {{0.0, -0.131, 0.425}, {1, 0, 0, 0}, 2, {0, 1, 0}},
    // wrist_1_link: pos="0 0 0.392" quat="1 0 1 0", joint wrist_1_joint
    {{0.0, 0.0, 0.392}, {1, 0, 1, 0}, 3, {0, 1, 0}},
    // wrist_2_link: pos="0 0.127 0", joint wrist_2_joint axis="0 0 1"
    {{0.0, 0.127, 0.0}, {1, 0, 0, 0}, 4, {0, 0, 1}},
    // wrist_3_link: pos="0 0 0.1", joint wrist_3_joint
    {{0.0, 0.0, 0.1}, {1, 0, 0, 0}, 5, {0, 1, 0}},
    // suction_tool: pos="0 0.1 0" quat="-1 1 0 0" (welded to the flange)
    {{0.0, 0.1, 0.0}, {-1, 1, 0, 0}, -1, {0, 0, 0}},
};

// The base body: quat="0 0 0 -1" at the world origin (cell.xml keeps Menagerie's orientation).
constexpr double kBaseQuat[4] = {0, 0, 0, -1};
// Site "tcp" in suction_tool: pos="0 0 0.12".
constexpr double kTcp[3] = {0.0, 0.0, 0.12};

Eigen::Quaterniond normalized(const double q[4]) {
  return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();
}

}  // namespace

const std::array<std::string_view, Ur5eKinematics::kNumBodies>&
Ur5eKinematics::body_names() noexcept {
  static constexpr std::array<std::string_view, kNumBodies> kNames = {
      "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link",
      "wrist_2_link",  "wrist_3_link",   "suction_tool"};
  return kNames;
}

void Ur5eKinematics::compute(const std::array<double, kNumJoints>& q, Result& out) noexcept {
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Quaterniond r = normalized(kBaseQuat);
  for (std::size_t i = 0; i < kNumBodies; ++i) {
    const BodySpec& b = kChain[i];
    p += r * Eigen::Vector3d(b.pos[0], b.pos[1], b.pos[2]);
    r = r * normalized(b.quat);
    if (b.joint >= 0) {
      const Eigen::Vector3d axis(b.axis[0], b.axis[1], b.axis[2]);
      r = r * Eigen::Quaterniond(Eigen::AngleAxisd(q[static_cast<std::size_t>(b.joint)], axis));
    }
    r.normalize();
    out.bodies[i].position = p;
    out.bodies[i].orientation = r;
  }
  out.tcp = p + r * Eigen::Vector3d(kTcp[0], kTcp[1], kTcp[2]);
}

}  // namespace rcs::bridge
