#include "rcs/api/protocol.hpp"

#include <algorithm>
#include <array>

namespace rcs::api {

namespace {

constexpr std::array<std::string_view, kNumErrorCodes> kErrorNames = {
    "OK",        "BUSY",     "INVALID_ARGUMENT", "UNKNOWN_COMMAND", "BAD_SCHEMA_VERSION",
    "MALFORMED", "REJECTED", "ID_REUSED",        "INTERNAL",
};

constexpr std::array<std::string_view, kNumCommandTypes> kCommandNames = {
    "MoveJ", "MoveL", "PickPlace",  "RunJob",   "Stop",
    "EStop", "Reset", "SetPayload", "GetState", "Ping",
};

constexpr std::array<std::string_view, kNumRobotModes> kModeNames = {
    "IDLE", "PLANNING", "MOVING", "STOPPING", "FAULT", "ESTOP", "RECOVERING",
};

// The variant index must equal the CommandType value.
static_assert(std::variant_size_v<Command> == kNumCommandTypes);
static_assert(std::is_same_v<std::variant_alternative_t<0, Command>, MoveJ>);
static_assert(std::is_same_v<std::variant_alternative_t<3, Command>, RunJob>);
static_assert(std::is_same_v<std::variant_alternative_t<7, Command>, SetPayload>);
static_assert(std::is_same_v<std::variant_alternative_t<9, Command>, Ping>);
static_assert(static_cast<std::size_t>(CommandType::kPing) == 9);

bool same_array(const JointArray& a, const JointArray& b) noexcept {
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    if (!(a[i] == b[i])) return false;
  }
  return true;
}

// The items in use (num_items of them; a.num_items == b.num_items is checked by the caller).
bool items_equal(const RobotStateSnapshot& a, const RobotStateSnapshot& b) noexcept {
  const std::size_t n = std::min<std::size_t>(a.num_items, kMaxStateItems);
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t k = 0; k < a.items[i].size(); ++k) {
      if (!(a.items[i][k] == b.items[i][k])) return false;
    }
  }
  return true;
}

}  // namespace

std::string_view to_string(ErrorCode code) noexcept {
  const auto i = static_cast<std::size_t>(code);
  return i < kErrorNames.size() ? kErrorNames[i] : std::string_view{"UNKNOWN_ERROR"};
}

std::optional<ErrorCode> error_code_from_int(std::uint64_t value) noexcept {
  if (value >= kNumErrorCodes) return std::nullopt;
  return static_cast<ErrorCode>(value);
}

std::string_view to_string(RobotMode mode) noexcept {
  const auto i = static_cast<std::size_t>(mode);
  return i < kModeNames.size() ? kModeNames[i] : std::string_view{"UNKNOWN_MODE"};
}

CommandType command_type(const Command& cmd) noexcept {
  return static_cast<CommandType>(cmd.index());
}

std::string_view command_name(CommandType type) noexcept {
  const auto i = static_cast<std::size_t>(type);
  return i < kCommandNames.size() ? kCommandNames[i] : std::string_view{};
}

std::optional<CommandType> command_from_name(std::string_view name) noexcept {
  for (std::size_t i = 0; i < kCommandNames.size(); ++i) {
    if (kCommandNames[i] == name) return static_cast<CommandType>(i);
  }
  return std::nullopt;
}

bool is_read_only(CommandType type) noexcept {
  return type == CommandType::kGetState || type == CommandType::kPing;
}

bool is_motion(CommandType type) noexcept {
  return type == CommandType::kMoveJ || type == CommandType::kMoveL ||
         type == CommandType::kPickPlace || type == CommandType::kRunJob;
}

Eigen::Isometry3d Pose::isometry() const {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = orientation.normalized().toRotationMatrix();
  t.translation() = position;
  return t;
}

bool operator==(const Pose& a, const Pose& b) noexcept {
  return a.position == b.position && a.orientation.coeffs() == b.orientation.coeffs();
}
bool operator==(const MoveJ& a, const MoveJ& b) noexcept {
  return a.q == b.q && a.speed_scale == b.speed_scale;
}
bool operator==(const MoveL& a, const MoveL& b) noexcept {
  return a.pose == b.pose && a.speed_scale == b.speed_scale;
}
bool operator==(const PickPlace& a, const PickPlace& b) noexcept {
  return a.box_id == b.box_id;
}
bool operator==(const RunJob& a, const RunJob& b) noexcept {
  return a.box_ids == b.box_ids;
}
bool operator==(const SetPayload& a, const SetPayload& b) noexcept {
  return a.mass == b.mass && a.com == b.com;
}
bool operator==(const Request& a, const Request& b) noexcept {
  return a.schema_version == b.schema_version && a.id == b.id && a.command == b.command;
}
bool operator==(const RobotStateSnapshot& a, const RobotStateSnapshot& b) noexcept {
  return a.sequence == b.sequence && a.timestamp_ns == b.timestamp_ns && a.mode == b.mode &&
         a.fault_code == b.fault_code && a.job_id == b.job_id && same_array(a.q, b.q) &&
         same_array(a.qd, b.qd) && same_array(a.tau, b.tau) && a.num_items == b.num_items &&
         (a.num_items == 0 || a.held_item == b.held_item) && items_equal(a, b);
}
bool operator==(const Reply& a, const Reply& b) noexcept {
  return a.schema_version == b.schema_version && a.id == b.id && a.code == b.code &&
         a.message == b.message && a.result == b.result;
}

}  // namespace rcs::api
