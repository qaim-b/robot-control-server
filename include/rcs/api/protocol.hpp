// Message types of the robot-control-server API (milestone M4).
//
// These are the decoded, typed forms of the msgpack messages described in docs/protocol.md.
// The wire encoding lives in codec.hpp; semantic checks (joint limits, NaN, ...) in
// validation.hpp. Nothing here depends on ZeroMQ.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
#include <vector>

namespace rcs::api {

// ---------------------------------------------------------------------------------------------
// Versioning
// ---------------------------------------------------------------------------------------------
// Every request, reply and state message carries `schema_version`. The server accepts requests
// whose version lies in [kMinSchemaVersion, kSchemaVersion] and always replies with
// kSchemaVersion. Additive changes (new optional fields, new commands, new error codes) keep the
// version; removing or renaming a field or changing its meaning bumps it. See docs/protocol.md.
inline constexpr std::uint32_t kSchemaVersion = 1;
inline constexpr std::uint32_t kMinSchemaVersion = 1;

inline constexpr std::size_t kNumJoints = 6;

// Commands use Eigen fixed-size types because the planner (M5) consumes Eigen.
using JointVector = Eigen::Matrix<double, 6, 1>;
// The state snapshot uses plain arrays so that RobotStateSnapshot stays trivially copyable and
// can be published by the RT thread through the seqlock (M2) without conversion.
using JointArray = std::array<double, kNumJoints>;

// ---------------------------------------------------------------------------------------------
// Error codes (the `code` field of every reply). Values are part of the wire format: never
// renumber, only append.
// ---------------------------------------------------------------------------------------------
enum class ErrorCode : std::uint8_t {
  kOk = 0,                // executed / accepted
  kBusy = 1,              // backend queue full; NOT executed; retry later (same id is fine)
  kInvalidArgument = 2,   // args failed validation (types, NaN, joint limits, ranges)
  kUnknownCommand = 3,    // `cmd` is not a command name of this schema version
  kBadSchemaVersion = 4,  // `schema_version` missing or outside the supported range
  kMalformed = 5,         // not msgpack, not a map, missing/ill-typed `id` or `cmd`, bad frames
  kRejected = 6,          // backend refused it in its current state (e.g. EStop latched)
  kIdReused = 7,          // request id already used by this client for a different request
  kInternal = 8,          // unexpected server-side failure (bug); the request may not have run
};
inline constexpr std::uint8_t kNumErrorCodes = 9;

std::string_view to_string(ErrorCode code) noexcept;
std::optional<ErrorCode> error_code_from_int(std::uint64_t value) noexcept;

// ---------------------------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------------------------
struct Pose {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();               // metres, base frame
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  // unit quaternion
  Eigen::Isometry3d isometry() const;
};

struct MoveJ {
  JointVector q = JointVector::Zero();  // target joint positions [rad]
  double speed_scale = 1.0;             // fraction of max joint speed, (0, 1]
};
struct MoveL {
  Pose pose;                 // target tool pose
  double speed_scale = 1.0;  // fraction of max Cartesian speed, (0, 1]
};
struct PickPlace {
  std::uint32_t box_id = 0;  // which box of the cell, [0, num_boxes)
};
struct RunJob {
  std::vector<std::uint32_t> box_ids;  // pick-and-place these boxes in this order
};
struct Stop {};   // controlled stop: decelerate along the path, drop queued motions
struct EStop {};  // emergency stop: immediate brake, latched until Reset
struct Reset {};  // clear a fault / EStop latch
struct SetPayload {
  double mass = 0.0;                              // kg
  Eigen::Vector3d com = Eigen::Vector3d::Zero();  // centre of mass in the flange frame [m]
};
struct GetState {};
struct Ping {};  // liveness check / heartbeat

// The order of the alternatives equals the order of CommandType (checked in protocol.cpp).
using Command =
    std::variant<MoveJ, MoveL, PickPlace, RunJob, Stop, EStop, Reset, SetPayload, GetState, Ping>;
// The subset that goes to CommandSink::submit (see backend.hpp).
using MotionCommand = std::variant<MoveJ, MoveL, PickPlace, RunJob>;

enum class CommandType : std::uint8_t {
  kMoveJ,
  kMoveL,
  kPickPlace,
  kRunJob,
  kStop,
  kEStop,
  kReset,
  kSetPayload,
  kGetState,
  kPing,
};
inline constexpr std::size_t kNumCommandTypes = 10;

CommandType command_type(const Command& cmd) noexcept;
std::string_view command_name(CommandType type) noexcept;  // wire name, e.g. "MoveJ"
std::optional<CommandType> command_from_name(std::string_view name) noexcept;
// Read-only commands are safe to execute twice, so they bypass the idempotency cache.
bool is_read_only(CommandType type) noexcept;
bool is_motion(CommandType type) noexcept;

struct Request {
  std::uint32_t schema_version = kSchemaVersion;
  std::uint64_t id = 0;  // client-chosen; (client identity, id) is the idempotency key
  Command command;
};

// ---------------------------------------------------------------------------------------------
// Robot state (GetState reply and the PUB stream)
// ---------------------------------------------------------------------------------------------
// Values are part of the wire format: never renumber. Matches the M6 state machine.
enum class RobotMode : std::uint8_t {
  kIdle = 0,
  kPlanning = 1,
  kMoving = 2,
  kStopping = 3,
  kFault = 4,
  kEStop = 5,
  kRecovering = 6,
};
inline constexpr std::uint8_t kNumRobotModes = 7;
std::string_view to_string(RobotMode mode) noexcept;

// Scene items in the state (M5, additive): the world pose of each grocery item's centre,
// x, y, z [m] then the unit quaternion w, x, y, z.
inline constexpr std::size_t kMaxStateItems = 16;
using ItemPose = std::array<double, 7>;

struct RobotStateSnapshot {
  std::uint64_t sequence = 0;      // sample counter of the writer (control cycle); may repeat
                                   // across reads, never on the state stream (StatePublisher)
  std::uint64_t timestamp_ns = 0;  // CLOCK_MONOTONIC time of the sample [ns]
  RobotMode mode = RobotMode::kIdle;
  std::uint32_t fault_code = 0;  // 0 = no fault
  std::uint64_t job_id = 0;      // job being executed, 0 = none
  JointArray q{};                // joint positions [rad]
  JointArray qd{};               // joint velocities [rad/s]
  JointArray tau{};              // joint torques [N m]
  // M5: the items of the plant's scene. num_items == 0 (no scene): `items` and `held_item` are
  // not sent.
  std::uint32_t num_items = 0;
  std::int32_t held_item = -1;  // index of the item on the suction cup, -1 = none
  std::array<ItemPose, kMaxStateItems> items{};
};
static_assert(std::is_trivially_copyable_v<RobotStateSnapshot>,
              "the RT thread publishes this through a seqlock");

// ---------------------------------------------------------------------------------------------
// Replies
// ---------------------------------------------------------------------------------------------
struct JobAccepted {
  std::uint64_t job_id = 0;  // motion commands: id of the queued job
};
struct Pong {
  std::uint64_t server_time_ns = 0;  // CLOCK_MONOTONIC of the server when it answered
};
using ReplyResult = std::variant<std::monostate, JobAccepted, RobotStateSnapshot, Pong>;

struct Reply {
  std::uint32_t schema_version = kSchemaVersion;
  std::optional<std::uint64_t> id;  // echo of the request id; empty if it could not be read
  ErrorCode code = ErrorCode::kOk;
  std::string message;  // human-readable detail, empty on success
  ReplyResult result;   // only for code == kOk
};

// Equality (used by round-trip tests and the fuzz target). Doubles compare bitwise-equal
// semantics via ==, so NaN != NaN, as in IEEE 754.
bool operator==(const Pose& a, const Pose& b) noexcept;
bool operator==(const MoveJ& a, const MoveJ& b) noexcept;
bool operator==(const MoveL& a, const MoveL& b) noexcept;
bool operator==(const PickPlace& a, const PickPlace& b) noexcept;
bool operator==(const RunJob& a, const RunJob& b) noexcept;
bool operator==(const SetPayload& a, const SetPayload& b) noexcept;
inline bool operator==(const Stop&, const Stop&) noexcept {
  return true;
}
inline bool operator==(const EStop&, const EStop&) noexcept {
  return true;
}
inline bool operator==(const Reset&, const Reset&) noexcept {
  return true;
}
inline bool operator==(const GetState&, const GetState&) noexcept {
  return true;
}
inline bool operator==(const Ping&, const Ping&) noexcept {
  return true;
}
bool operator==(const Request& a, const Request& b) noexcept;
bool operator==(const RobotStateSnapshot& a, const RobotStateSnapshot& b) noexcept;
inline bool operator==(const JobAccepted& a, const JobAccepted& b) noexcept {
  return a.job_id == b.job_id;
}
inline bool operator==(const Pong& a, const Pong& b) noexcept {
  return a.server_time_ns == b.server_time_ns;
}
bool operator==(const Reply& a, const Reply& b) noexcept;

}  // namespace rcs::api
