// Binary log format: one fixed-size LogRecord per RT cycle, after a self-describing file header.
//
// File layout (little-endian, x86-64):
//   LogFileHeader   64 bytes: magic "RCSLOG\0\0", version, header_size, record_size, ...
//   schema text     header.schema_size bytes of ASCII, then zero padding up to header_size
//   records         header.record_size bytes each, until end of file
//
// The schema text lists the record fields and the enum names, one "key=value" per line:
//   fields=cycle:u8:1:0,scheduled_ns:i8:1:8,...      name:numpy type:count:byte offset
//   states=Idle,Planning,...   events=...   faults=...   flags=...   (added by the writer)
// so scripts/replay_log.py builds its numpy dtype from the file itself and fails loudly if the
// layout and the record size disagree. Bump kLogVersion on any change to LogRecord.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>

#include "rcs/driver/robot_driver.hpp"

namespace rcs::obs {

inline constexpr std::array<char, 8> kLogMagic{'R', 'C', 'S', 'L', 'O', 'G', '\0', '\0'};
inline constexpr std::uint32_t kLogVersion = 1;

/// Per-cycle flag bits in LogRecord::flags.
enum LogFlag : std::uint32_t {
  kFlagPrevOverrun = 1U << 0,       ///< the previous cycle overran
  kFlagHeartbeatExpired = 1U << 1,  ///< the heartbeat deadline passed this cycle
  kFlagReadError = 1U << 2,         ///< driver read failed (q, qd are the last good sample)
  kFlagWriteError = 1U << 3,        ///< driver write failed
  kFlagTransition = 1U << 4,        ///< the state changed this cycle
  kFlagRejected = 1U << 5,          ///< an event was rejected this cycle
  kFlagRequest = 1U << 6,           ///< a client request was received this cycle
  kFlagStopDone = 1U << 7,          ///< a stop (controlled or brake) reached standstill
};
inline constexpr const char* kLogFlagNames =
    "prev_overrun,heartbeat_expired,read_error,write_error,transition,rejected,request,stop_done";

/// One RT cycle. Fixed size, no padding holes, trivially copyable.
struct LogRecord {
  std::uint64_t cycle{0};
  std::int64_t scheduled_ns{0};      ///< intended wake-up time (CLOCK_MONOTONIC)
  std::int64_t wake_ns{0};           ///< actual wake-up time
  std::int64_t end_ns{0};            ///< time the record was filled in (end of the cycle body)
  std::int64_t heartbeat_age_ns{0};  ///< now - last client heartbeat, -1 if none yet
  driver::JointVector q{};           ///< measured position, rad
  driver::JointVector qd{};          ///< measured velocity, rad/s
  driver::JointVector tau{};         ///< measured torque, N·m
  driver::JointVector q_ref{};       ///< reference position, rad
  driver::JointVector qd_ref{};      ///< reference velocity, rad/s
  driver::JointVector cmd{};         ///< command sent: velocity (rad/s) or torque (N·m) by mode
  std::uint8_t state{0};             ///< safety::State after this cycle
  std::uint8_t mode{0};              ///< driver::CommandMode of the command
  std::uint8_t fault{0};             ///< control::FaultCode latched (0 = none)
  std::uint8_t event{0xFF};          ///< last safety::Event fired this cycle (0xFF = none)
  std::uint32_t flags{0};            ///< LogFlag bits
};

static_assert(std::is_trivially_copyable_v<LogRecord>);
static_assert(std::is_standard_layout_v<LogRecord>);
static_assert(sizeof(LogRecord) == 5 * 8 + 6 * 6 * 8 + 8, "LogRecord must have no padding");

struct LogFileHeader {
  std::array<char, 8> magic{kLogMagic};
  std::uint32_t version{kLogVersion};
  std::uint32_t header_size{0};  ///< bytes before the first record (64 + schema + padding)
  std::uint32_t record_size{static_cast<std::uint32_t>(sizeof(LogRecord))};
  std::uint32_t num_joints{static_cast<std::uint32_t>(driver::kNumJoints)};
  std::int64_t period_ns{0};           ///< RT period
  std::int64_t start_monotonic_ns{0};  ///< CLOCK_MONOTONIC when the file was opened
  std::int64_t start_realtime_ns{0};   ///< CLOCK_REALTIME at the same moment (wall-clock anchor)
  std::uint32_t schema_size{0};        ///< bytes of schema text after this header
  std::uint32_t reserved0{0};
  std::array<std::uint8_t, 8> reserved1{};
};
static_assert(sizeof(LogFileHeader) == 64);
static_assert(std::is_trivially_copyable_v<LogFileHeader>);

/// Field descriptor: name, numpy type code, element count, byte offset.
struct LogField {
  const char* name;
  const char* type;
  std::uint32_t count;
  std::uint32_t offset;
  std::uint32_t element_size;
};

// clang-format off
inline constexpr std::array<LogField, 16> kLogFields{{
  {"cycle",            "u8", 1,                 offsetof(LogRecord, cycle),            8},
  {"scheduled_ns",     "i8", 1,                 offsetof(LogRecord, scheduled_ns),     8},
  {"wake_ns",          "i8", 1,                 offsetof(LogRecord, wake_ns),          8},
  {"end_ns",           "i8", 1,                 offsetof(LogRecord, end_ns),           8},
  {"heartbeat_age_ns", "i8", 1,                 offsetof(LogRecord, heartbeat_age_ns), 8},
  {"q",                "f8", driver::kNumJoints, offsetof(LogRecord, q),               8},
  {"qd",               "f8", driver::kNumJoints, offsetof(LogRecord, qd),              8},
  {"tau",              "f8", driver::kNumJoints, offsetof(LogRecord, tau),             8},
  {"q_ref",            "f8", driver::kNumJoints, offsetof(LogRecord, q_ref),           8},
  {"qd_ref",           "f8", driver::kNumJoints, offsetof(LogRecord, qd_ref),          8},
  {"cmd",              "f8", driver::kNumJoints, offsetof(LogRecord, cmd),             8},
  {"state",            "u1", 1,                 offsetof(LogRecord, state),            1},
  {"mode",             "u1", 1,                 offsetof(LogRecord, mode),             1},
  {"fault",            "u1", 1,                 offsetof(LogRecord, fault),            1},
  {"event",            "u1", 1,                 offsetof(LogRecord, event),            1},
  {"flags",            "u4", 1,                 offsetof(LogRecord, flags),            4},
}};
// clang-format on

/// The field table must tile LogRecord exactly: in order, no gaps, no overlap.
[[nodiscard]] consteval bool log_fields_tile_record() {
  std::size_t expected = 0;
  for (const LogField& f : kLogFields) {
    if (f.offset != expected) {
      return false;
    }
    expected += std::size_t{f.count} * f.element_size;
  }
  return expected == sizeof(LogRecord);
}
static_assert(log_fields_tile_record(), "kLogFields does not match LogRecord");

/// "fields=name:type:count:offset,..." for the file header.
[[nodiscard]] std::string log_fields_schema();

}  // namespace rcs::obs
