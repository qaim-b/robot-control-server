#include "rcs/api/validation.hpp"

#include <cmath>
#include <sstream>
#include <unordered_set>

namespace rcs::api {

namespace {

std::string fmt(double v) {
  std::ostringstream os;
  os.precision(6);
  os << v;
  return os.str();
}

std::optional<std::string> check_finite(const char* field, const double* v, std::size_t n) {
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(v[i])) {
      return std::string(field) + "[" + std::to_string(i) + "] is " + fmt(v[i]) +
             " (must be finite)";
    }
  }
  return std::nullopt;
}

std::optional<std::string> check_speed(double s) {
  if (!std::isfinite(s) || s <= 0.0 || s > 1.0) {
    return "args.speed_scale = " + fmt(s) + " is outside (0, 1]";
  }
  return std::nullopt;
}

std::optional<std::string> check_box(std::uint32_t id, const ValidationLimits& lim,
                                     const std::string& field) {
  if (id >= lim.num_boxes) {
    return field + " = " + std::to_string(id) + " is not a box of this cell (valid: 0.." +
           std::to_string(lim.num_boxes - 1) + ")";
  }
  return std::nullopt;
}

struct Validator {
  const ValidationLimits& lim;

  std::optional<std::string> operator()(const MoveJ& c) const {
    if (auto e = check_finite("args.q", c.q.data(), kNumJoints)) return e;
    for (Eigen::Index i = 0; i < c.q.size(); ++i) {
      if (c.q[i] < lim.q_min[i] || c.q[i] > lim.q_max[i]) {
        return "args.q[" + std::to_string(i) + "] = " + fmt(c.q[i]) + " rad is outside [" +
               fmt(lim.q_min[i]) + ", " + fmt(lim.q_max[i]) + "]";
      }
    }
    return check_speed(c.speed_scale);
  }

  std::optional<std::string> operator()(const MoveL& c) const {
    if (auto e = check_finite("args.pose.position", c.pose.position.data(), 3)) return e;
    const double wxyz[4] = {c.pose.orientation.w(), c.pose.orientation.x(), c.pose.orientation.y(),
                            c.pose.orientation.z()};
    if (auto e = check_finite("args.pose.orientation", wxyz, 4)) return e;
    const double dist = (c.pose.position - lim.workspace_center).norm();
    if (dist > lim.workspace_radius) {
      return "args.pose.position is " + fmt(dist) + " m from the base, outside the workspace (" +
             fmt(lim.workspace_radius) + " m)";
    }
    const double norm = c.pose.orientation.norm();
    if (std::abs(norm - 1.0) > lim.quaternion_norm_tolerance) {
      return "args.pose.orientation has norm " + fmt(norm) + " (must be a unit quaternion)";
    }
    return check_speed(c.speed_scale);
  }

  std::optional<std::string> operator()(const PickPlace& c) const {
    return check_box(c.box_id, lim, "args.box_id");
  }

  std::optional<std::string> operator()(const RunJob& c) const {
    if (c.box_ids.empty()) return std::string("args.box_ids is empty");
    if (c.box_ids.size() > lim.max_job_boxes) {
      return "args.box_ids has " + std::to_string(c.box_ids.size()) + " entries (max " +
             std::to_string(lim.max_job_boxes) + ")";
    }
    std::unordered_set<std::uint32_t> seen;
    for (std::size_t i = 0; i < c.box_ids.size(); ++i) {
      const std::string field = "args.box_ids[" + std::to_string(i) + "]";
      if (auto e = check_box(c.box_ids[i], lim, field)) return e;
      if (!seen.insert(c.box_ids[i]).second) {
        return field + " = " + std::to_string(c.box_ids[i]) + " is listed twice";
      }
    }
    return std::nullopt;
  }

  std::optional<std::string> operator()(const SetPayload& c) const {
    if (!std::isfinite(c.mass) || c.mass < 0.0 || c.mass > lim.max_payload_mass) {
      return "args.mass = " + fmt(c.mass) + " kg is outside [0, " + fmt(lim.max_payload_mass) + "]";
    }
    if (auto e = check_finite("args.com", c.com.data(), 3)) return e;
    if (c.com.norm() > lim.max_com_offset) {
      return "args.com is " + fmt(c.com.norm()) + " m from the flange (max " +
             fmt(lim.max_com_offset) + ")";
    }
    return std::nullopt;
  }

  // Stop, EStop, Reset, GetState, Ping have no arguments.
  template <class T>
  std::optional<std::string> operator()(const T&) const {
    return std::nullopt;
  }
};

}  // namespace

std::optional<std::string> validate(const Command& cmd, const ValidationLimits& limits) {
  return std::visit(Validator{limits}, cmd);
}

}  // namespace rcs::api
