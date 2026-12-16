// Forward kinematics for the live viewer: joint positions -> world poses of the arm's bodies.
//
// The viewer does no robot maths (viewer/FORMAT.md): every `state` message must carry the world
// pose of each moving body. The API's state stream has only joint positions, so the bridge runs
// forward kinematics itself. The chain is the UR5e with the suction tool of
// arm-motion-control/models/ur5e_torque.xml, placed as in models/cell.xml (base at the world
// origin, rotated pi about z). It is the MuJoCo body tree, composed the way MuJoCo composes it:
//
//   x_child = x_parent + R_parent * pos_child
//   R_child = R_parent * R(quat_child) * R(axis_child, q_joint)        (hinge at the body origin)
//
// tests/bridge/test_kinematics.cpp checks it against MuJoCo 4.1.0's mj_kinematics (xpos, xquat,
// site_xpos) on 64 configurations (fixture made by tests/bridge/make_fk_fixture.py).
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <string_view>

namespace rcs::bridge {

struct BodyPose {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();               // world, metres
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  // world, unit
};

class Ur5eKinematics {
 public:
  static constexpr std::size_t kNumJoints = 6;
  // The moving bodies, in this order: shoulder_link, upper_arm_link, forearm_link, wrist_1_link,
  // wrist_2_link, wrist_3_link, suction_tool. ("base" does not move.)
  static constexpr std::size_t kNumBodies = 7;
  static const std::array<std::string_view, kNumBodies>& body_names() noexcept;

  struct Result {
    std::array<BodyPose, kNumBodies> bodies;
    Eigen::Vector3d tcp = Eigen::Vector3d::Zero();  // site "tcp" (the suction cup face), world
  };

  // q in the API's joint order (shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3),
  // radians. Allocation-free.
  static void compute(const std::array<double, kNumJoints>& q, Result& out) noexcept;
};

}  // namespace rcs::bridge
