// The live-viewer protocol ("amc-live" version 1, amc viewer/FORMAT.md section 3): JSON text
// messages over a WebSocket. This file is the pure translation layer: parsing viewer commands
// (3.2) and building the server messages (3.1). It knows nothing of sockets or ZeroMQ.
//
// Additions to FORMAT.md 3, all additive (readers ignore unknown fields, FORMAT.md version
// rules). They are documented in docs/bridge.md, "Schema decisions":
//   - state.seq: the controller's sample counter (docs/protocol.md section 6), strictly
//     increasing on the stream. A viewer can see gaps (dropped frames) from it.
//   - status.state "offline": no state from the controller for a while (stale_after).
//   - error codes "unavailable" (the controller did not answer, or is not connected) and
//     "internal" (the controller answered with an error that a correct bridge never causes).
//   - status.job.progress is null: the API does not report job progress.
// Moving items (M5) need no addition: hello.bodies lists the item bodies after the arm's, and
// each state carries their poses after the arm's (FORMAT.md 3.1, "bodies").
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "rcs/bridge/kinematics.hpp"

namespace rcs::bridge::live {

inline constexpr std::string_view kProtocol = "amc-live";
inline constexpr int kVersion = 1;

// Error codes of FORMAT.md 3.2, plus the bridge's two additions.
namespace code {
inline constexpr std::string_view kMalformed = "malformed";
inline constexpr std::string_view kUnknownCommand = "unknown_command";
inline constexpr std::string_view kInvalidArgument = "invalid_argument";
inline constexpr std::string_view kBusy = "busy";
inline constexpr std::string_view kRejected = "rejected";
inline constexpr std::string_view kUnavailable = "unavailable";  // bridge addition
inline constexpr std::string_view kInternal = "internal";        // bridge addition
}  // namespace code

enum class Cmd : std::uint8_t { kSendJob, kStop, kEStop, kReset };
inline constexpr std::size_t kNumCmds = 4;
std::string_view to_string(Cmd cmd) noexcept;  // wire name: "send_job", "stop", "estop", "reset"

struct Command {
  std::string id;  // the viewer's id, echoed in the answer
  Cmd cmd = Cmd::kEStop;
  std::string item;  // send_job: args.item
};

struct CommandError {
  std::optional<std::string> id;   // nullopt -> "id": null
  std::optional<std::string> cmd;  // nullopt -> "cmd": null
  std::string_view code;
  std::string message;
};

// One text message from a viewer. Checks the shape only: {"type": "command", "id": string,
// "cmd": string, "args": object (send_job: "item": string)}. Whether the item exists, and
// whether the command is allowed now, is the Translator's business.
std::variant<Command, CommandError> parse_command(std::string_view text);

// --- server -> viewer messages ------------------------------------------------------------

struct HelloInfo {
  std::string server;        // hello.server, e.g. "rcs-bridge 0.1"
  std::string scene_bundle;  // hello.scene.bundle
  std::vector<std::string> items;
  std::string channel_source;  // where q, qd and tau come from (shown in the viewer)
  // Joint limits for the q channel and their source; empty source = no limits sent.
  std::array<double, 6> q_lower{}, q_upper{};
  std::string q_limits_source;
  std::array<double, 6> tau_limit{};  // symmetric torque limits; empty source = none
  std::string tau_limits_source;
  // Bundle bodies streamed after the arm's (the grocery items, moved by the controller's
  // plant); empty = the arm only.
  std::vector<std::string> item_bodies;
};
std::string hello(const HelloInfo& info);

using ItemPose = std::array<double, 7>;  // x, y, z, qw, qx, qy, qz (world frame)

struct StateFrame {
  double t = 0.0;  // seconds on the bridge's timeline (see Translator)
  std::uint64_t seq = 0;
  const Ur5eKinematics::Result* fk = nullptr;
  std::span<const ItemPose> items;  // poses of HelloInfo::item_bodies, in that order
  std::array<double, 6> q{}, qd{}, tau{};
};
std::string state(const StateFrame& f);

struct JobInfo {
  std::string id;     // "J<api job id>"
  std::string item;   // the item, if this bridge sent the job
  std::string phase;  // "Planning", "Moving", ...
};
std::string status(double t, std::string_view state_name, const std::optional<JobInfo>& job,
                   const std::optional<std::string>& fault);

std::string event(double t, std::string_view kind, std::string_view label);
std::string ack(std::string_view id, Cmd cmd, const std::optional<std::string>& job = {});
std::string error(const std::optional<std::string>& id, const std::optional<std::string>& cmd,
                  std::string_view error_code, std::string_view message);
inline std::string error(const CommandError& e) {
  return error(e.id, e.cmd, e.code, e.message);
}

}  // namespace rcs::bridge::live
