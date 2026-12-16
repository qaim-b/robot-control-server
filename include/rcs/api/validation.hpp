// Semantic validation of decoded commands: every number finite, joints inside their limits,
// speed scale in (0, 1], box ids known, payload plausible. A command that fails is answered with
// INVALID_ARGUMENT and never reaches the CommandSink.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "rcs/api/protocol.hpp"

namespace rcs::api {

struct ValidationLimits {
  // UR5e joint ranges from arm-motion-control/models/ur5e_torque.xml: +-2 pi everywhere except
  // the elbow (+-pi).
  JointVector q_min =
      (JointVector() << -6.28319, -6.28319, -3.1415, -6.28319, -6.28319, -6.28319).finished();
  JointVector q_max =
      (JointVector() << 6.28319, 6.28319, 3.1415, 6.28319, 6.28319, 6.28319).finished();
  // MoveL targets must lie inside this ball around the base (UR5e reach is 0.85 m).
  Eigen::Vector3d workspace_center = Eigen::Vector3d::Zero();
  double workspace_radius = 1.0;            // m
  double quaternion_norm_tolerance = 1e-3;  // | |q| - 1 | allowed
  std::uint32_t num_boxes = 12;             // valid box ids are [0, num_boxes)
  std::size_t max_job_boxes = 64;           // longest RunJob list
  double max_payload_mass = 5.0;            // kg (UR5e rated payload)
  double max_com_offset = 0.5;              // m, |com| in the flange frame
};

// nullopt if the command is valid, otherwise a message naming the offending field, e.g.
// "args.q[2] = 4 rad is outside [-3.1415, 3.1415]".
std::optional<std::string> validate(const Command& cmd, const ValidationLimits& limits);

}  // namespace rcs::api
