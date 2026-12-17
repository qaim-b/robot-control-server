// Process image: the fixed-size block of POSIX shared memory that the server and the plant
// exchange every cycle. It plays the part of EtherCAT's cyclic process data:
//
//   EtherCAT                              here
//   RxPDO (master -> drive outputs)       ProcessImage::command   (server writes, plant reads)
//   TxPDO (drive inputs -> master)        ProcessImage::feedback  (plant writes, server reads)
//   working counter / lost frames         heartbeat that did not advance (a "missed cycle")
//   SM watchdog -> drive safe state       plant: no fresh command for N cycles -> safe brake
//   controlword / statusword (CiA 402)    CommandMsg::control / FeedbackMsg::status
//   digital output (vacuum valve)         CommandMsg::tool                (M5)
//   a vision system's object poses        ProcessImage::scene             (M5, display only)
//
// Layout (version kImageVersion, 1664 bytes, pinned by static_asserts below):
//
//   offset  size  field
//        0   128  ImageHeader: magic "RCSFBUS1", version, image size, joint count, the pid and
//                 attach count of each side. All atomics; magic is written last (release).
//      128   256  ShmSeqlock<CommandMsg>  command:  seq + 24 words (192-byte CommandMsg)
//      384   256  ShmSeqlock<FeedbackMsg> feedback: seq + 31 words (248-byte FeedbackMsg)
//      640  1024  ShmSeqlock<SceneMsg>    scene:    seq + 118 words (944-byte SceneMsg), padded to
//                 the 128-byte line; plant -> anyone: where each grocery item is and which one
//                 the suction cup holds
//
// Version history: 1 (M3) had no scene channel and three reserved bytes where `tool` is now.
//
// Each direction has exactly one writer and is a seqlock (rcs/fieldbus/shm_seqlock.hpp), so
// neither side ever waits for the other and a reader can never use a torn message. Each message
// additionally carries a checksum over its own bytes, checked by the reader: a second, independent
// detector of torn or corrupted data that also works where ThreadSanitizer cannot see (across
// processes).
//
// Each message has two counters with different jobs:
//   - the channel's seqlock `seq` (the "sequence counter" of that direction): odd while a write
//     is in progress; protects against torn reads;
//   - the message's `heartbeat`: the writer's cycle counter, +1 per message. A reader that sees
//     the same heartbeat twice knows the writer missed a cycle (stale data); a heartbeat that
//     stops advancing means the writer is dead or stuck.
//
// All times are CLOCK_MONOTONIC nanoseconds. Server and plant run on the same kernel (two
// processes, or two containers sharing an IPC namespace), so their clocks are the same clock and
// one-way latencies can be computed directly from the stamps.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "rcs/driver/robot_driver.hpp"
#include "rcs/fieldbus/shm_seqlock.hpp"
#include "rcs/lockfree/cache_line.hpp"

namespace rcs::fieldbus {

using driver::JointVector;
using driver::kNumJoints;

/// "RCSFBUS1" as little-endian bytes.
inline constexpr std::uint64_t kImageMagic = 0x3153554246534352ULL;
/// Bump on any change to the layout or the meaning of a field.
inline constexpr std::uint32_t kImageVersion = 2;
/// Most items the scene channel carries (amc::sim::ScenarioConfig allows 1..16).
inline constexpr std::size_t kMaxSceneItems = 16;

// --- control word (server -> plant) ------------------------------------------------------------
/// Drive enabled: apply this command. Clear: the plant applies its safe brake (a clean shutdown
/// of the server sends one last command with this bit clear).
inline constexpr std::uint32_t kControlEnable = 1U << 0;

// --- status word (plant -> server) -------------------------------------------------------------
/// The plant received fresh commands within its tolerance and is applying them.
inline constexpr std::uint32_t kStatusServerLink = 1U << 0;
/// The plant is applying its safe brake instead of the command (see the reason bits).
inline constexpr std::uint32_t kStatusBraking = 1U << 1;
/// Reason: no fresh command for more than the plant's tolerance (server dead, stuck, or not
/// started yet).
inline constexpr std::uint32_t kStatusServerTimeout = 1U << 2;
/// Reason: the server cleared kControlEnable.
inline constexpr std::uint32_t kStatusDisabled = 1U << 3;
/// Reason: the command had a non-finite value or an unknown mode.
inline constexpr std::uint32_t kStatusBadCommand = 1U << 4;
/// The simulation state became non-finite; the plant stopped stepping (latched).
inline constexpr std::uint32_t kStatusSimFault = 1U << 5;
/// At least one joint torque was clamped to its limit this cycle.
inline constexpr std::uint32_t kStatusTorqueSaturated = 1U << 6;

/// Server -> plant, once per server cycle. 192 bytes.
struct CommandMsg {
  std::uint64_t heartbeat;  ///< +1 per message from this session, starting at 1
  std::uint64_t session;    ///< random id of the writing ShmDriver instance (never 0)
  std::int64_t stamp_ns;    ///< when it was written
  std::uint64_t cycle;      ///< the controller's own cycle counter (JointCommand::seq)
  std::uint32_t control;    ///< kControl* bits
  std::uint8_t mode;        ///< driver::CommandMode
  /// Suction valve: 1 = vacuum on, 0 = off. The plant follows it whenever it applies the
  /// command; while it brakes it keeps the vacuum as it is (an item is never dropped).
  std::uint8_t tool;
  std::uint8_t reserved[2];
  JointVector qd;          ///< velocity setpoint, rad/s (velocity mode)
  JointVector tau;         ///< torque, N·m (torque mode)
  JointVector tau_limit;   ///< largest |torque| the drive may apply, N·m
  std::uint64_t checksum;  ///< fieldbus::checksum() of every byte before this field
};

/// Plant -> server, once per plant cycle. 248 bytes.
struct FeedbackMsg {
  std::uint64_t heartbeat;     ///< plant cycle counter, +1 per cycle, starting at 1
  std::uint64_t session;       ///< random id of the plant instance (never 0)
  std::int64_t stamp_ns;       ///< when it was written (after the physics step)
  std::int64_t cycle_wake_ns;  ///< when this plant cycle started (RT thread wake-up)
  std::int64_t cmd_read_ns;    ///< when the plant read the command it applied in this step
  // Echo of the command applied in this step (all 0 when none was): lets the server measure the
  // round trip and see which of its commands the plant is acting on.
  std::uint64_t cmd_heartbeat;
  std::uint64_t cmd_session;
  std::int64_t cmd_stamp_ns;
  /// Plant cycle (heartbeat) in which the current brake began; 0 when not braking.
  std::uint64_t brake_since_heartbeat;
  std::int64_t brake_since_ns;     ///< wake-up time of that cycle; 0 when not braking
  std::uint32_t status;            ///< kStatus* bits
  std::uint32_t cmd_stale_cycles;  ///< consecutive plant cycles without a fresh command
  double sim_time_s;               ///< simulated time
  JointVector q;                   ///< joint position after the step, rad
  JointVector qd;                  ///< joint velocity after the step, rad/s
  JointVector tau;                 ///< torque applied during the step, N·m
  std::uint64_t checksum;          ///< fieldbus::checksum() of every byte before this field
};

/// Plant -> anyone, once per plant cycle: the simulated world beyond the arm. Not used by the
/// control loop; the server forwards it to API clients so a viewer can show the items moving.
/// In a real cell this would come from a vision system and a vacuum sensor. 944 bytes.
struct SceneMsg {
  std::uint64_t heartbeat;  ///< plant cycle in which it was written (FeedbackMsg::heartbeat)
  std::uint64_t session;    ///< plant session (FeedbackMsg::session)
  std::int64_t stamp_ns;    ///< when it was written
  std::uint32_t num_items;  ///< items in `poses` (<= kMaxSceneItems)
  std::int32_t held_item;   ///< index of the item on the suction cup, -1 = none
  std::uint32_t tool;       ///< vacuum state the plant applies (0 or 1)
  std::uint32_t reserved;
  /// World pose of each item's centre: x, y, z (m), then the unit quaternion w, x, y, z.
  std::array<std::array<double, 7>, kMaxSceneItems> poses;
  std::uint64_t checksum;  ///< fieldbus::checksum() of every byte before this field
};

/// Written once by the creating plant; read by everyone who attaches.
struct ImageHeader {
  std::atomic<std::uint64_t> magic;  ///< kImageMagic once initialised (stored last, release)
  std::atomic<std::uint32_t> version;
  std::atomic<std::uint32_t> image_size;  ///< sizeof(ProcessImage)
  std::atomic<std::uint32_t> num_joints;
  std::atomic<std::uint32_t> reserved;
  std::atomic<std::int64_t> plant_pid;   ///< pid of the plant that attached last (its namespace)
  std::atomic<std::int64_t> server_pid;  ///< pid of the server that attached last
  std::atomic<std::uint64_t> plant_attaches;
  std::atomic<std::uint64_t> server_attaches;
};

struct ProcessImage {
  ImageHeader header;
  alignas(lockfree::kCacheLineSize) ShmSeqlock<CommandMsg> command;
  alignas(lockfree::kCacheLineSize) ShmSeqlock<FeedbackMsg> feedback;
  alignas(lockfree::kCacheLineSize) ShmSeqlock<SceneMsg> scene;
};

/// Checksum of a message: every 8-byte word before its `checksum` field, mixed with a
/// multiply-xorshift step (each step is a bijection, so a message that differs from the one the
/// checksum was computed for in any single word always fails). Not cryptographic: it detects
/// torn and corrupted data, not tampering. ~30 ns for a FeedbackMsg.
template <typename Msg>
[[nodiscard]] std::uint64_t checksum(const Msg& msg) noexcept {
  static_assert(offsetof(Msg, checksum) + sizeof(std::uint64_t) == sizeof(Msg),
                "checksum must be the last field");
  static_assert(offsetof(Msg, checksum) % sizeof(std::uint64_t) == 0);
  constexpr std::size_t kWords = offsetof(Msg, checksum) / sizeof(std::uint64_t);
  const auto* bytes = reinterpret_cast<const unsigned char*>(&msg);
  std::uint64_t h = 0xcbf29ce484222325ULL;
  for (std::size_t i = 0; i < kWords; ++i) {
    std::uint64_t w = 0;
    std::memcpy(&w, bytes + i * sizeof(std::uint64_t), sizeof w);
    h ^= w;
    h *= 0x100000001b3ULL;
    h ^= h >> 29U;
  }
  return h;
}

/// Sets msg.checksum.
template <typename Msg>
void seal(Msg& msg) noexcept {
  msg.checksum = checksum(msg);
}

template <typename Msg>
[[nodiscard]] bool checksum_ok(const Msg& msg) noexcept {
  return msg.checksum == checksum(msg);
}

// --- the layout is part of the protocol: pin it ------------------------------------------------
static_assert(std::is_trivially_copyable_v<CommandMsg>);
static_assert(std::is_trivially_copyable_v<FeedbackMsg>);
static_assert(std::is_trivially_copyable_v<SceneMsg>);
static_assert(std::is_standard_layout_v<CommandMsg>);
static_assert(std::is_standard_layout_v<FeedbackMsg>);
static_assert(std::is_standard_layout_v<SceneMsg>);
static_assert(std::is_standard_layout_v<ProcessImage>);
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
static_assert(std::atomic<std::int64_t>::is_always_lock_free);
static_assert(sizeof(double) == 8 && sizeof(JointVector) == kNumJoints * sizeof(double));
static_assert(sizeof(CommandMsg) == 192);
static_assert(sizeof(FeedbackMsg) == 248);
static_assert(sizeof(SceneMsg) == 944);
static_assert(offsetof(CommandMsg, tool) == 37);
static_assert(offsetof(CommandMsg, qd) == 40);
static_assert(offsetof(FeedbackMsg, q) == 96);
static_assert(offsetof(SceneMsg, poses) == 40);
static_assert(offsetof(ProcessImage, command) == 128);
static_assert(offsetof(ProcessImage, feedback) == 384);
static_assert(offsetof(ProcessImage, scene) == 640);
static_assert(sizeof(ProcessImage) == 1664);

}  // namespace rcs::fieldbus
