// RobotDriver: the RT thread's only view of the robot (real hardware or a simulated plant).
//
// The RT loop calls, once per cycle and in this order:
//   read(state)   latest measured joint state        (noexcept, no allocation, bounded time)
//   write(cmd)    the command for the coming period  (noexcept, no allocation, bounded time)
// status() summarises the link. It is RT-safe too, and implementations must also make it safe to
// call from other threads (the metrics exporter reads it).
//
// The data types are plain, fixed-size and trivially copyable on purpose: they go through a
// Seqlock, into the binary log, and (M3) into a POSIX shared-memory "fieldbus" image, so they
// may not own heap memory or contain pointers. Use as_vector() to do linear algebra on them with
// Eigen without copying.
//
// Implementations: FakeDriver (a 6-joint double integrator, rcs/driver/fake_driver.hpp) and, from
// M3, ShmDriver (rcs/fieldbus/shm_driver.hpp), which exchanges these structs with the rcs_plant
// process through a POSIX shared-memory process image.
#pragma once

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace rcs::driver {

inline constexpr std::size_t kNumJoints = 6;

/// One value per joint. A plain array (not an Eigen type) so it stays trivially copyable.
using JointVector = std::array<double, kNumJoints>;

/// Eigen view of a JointVector (no copy, no allocation).
[[nodiscard]] inline Eigen::Map<Eigen::Matrix<double, kNumJoints, 1>> as_vector(
    JointVector& v) noexcept {
  return Eigen::Map<Eigen::Matrix<double, kNumJoints, 1>>(v.data());
}
[[nodiscard]] inline Eigen::Map<const Eigen::Matrix<double, kNumJoints, 1>> as_vector(
    const JointVector& v) noexcept {
  return Eigen::Map<const Eigen::Matrix<double, kNumJoints, 1>>(v.data());
}

/// Measured joint state: one sample per cycle.
struct JointState {
  std::uint64_t seq{0};      ///< sample counter; +1 per fresh sample (M3: detects stale data)
  std::int64_t stamp_ns{0};  ///< CLOCK_MONOTONIC time the sample was taken
  JointVector q{};           ///< position, rad
  JointVector qd{};          ///< velocity, rad/s
  JointVector tau{};         ///< measured (applied) joint torque, N·m
};

enum class CommandMode : std::uint8_t {
  /// The drive tracks `qd` with its own velocity loop; its torque is clamped to ±tau_limit.
  kVelocity = 0,
  /// The drive applies `tau` directly, clamped to ±tau_limit (M5: computed-torque control).
  kTorque = 1,
};

/// Command for the coming period.
struct JointCommand {
  std::uint64_t seq{0};  ///< cycle counter of the controller that produced it
  CommandMode mode{CommandMode::kVelocity};
  /// Suction tool output (M5): 1 = vacuum on, 0 = off. A drive or plant that has no tool ignores
  /// it. It is part of every command, the brake included, so a held item stays held.
  std::uint8_t tool{0};
  JointVector qd{};         ///< velocity setpoint, rad/s (kVelocity)
  JointVector tau{};        ///< torque, N·m (kTorque)
  JointVector tau_limit{};  ///< largest |torque| the drive may apply in either mode, N·m (>= 0)
};

enum class DriverResult : std::uint8_t {
  kOk = 0,
  kNotConnected,  ///< no link to the drive or plant
  kReadFailed,    ///< the sample could not be read (bus error, bad checksum, ...)
  kWriteFailed,   ///< the command could not be sent
  kStale,         ///< no new sample this cycle (unused: ShmDriver repeats the last sample, then
                  ///< reports kNotConnected beyond its stale tolerance)
  kDeviceFault,   ///< the drive reports a fault of its own
};

/// Link summary. Counters are totals since construction.
struct DriverStatus {
  bool connected{false};
  DriverResult last_read{DriverResult::kNotConnected};
  DriverResult last_write{DriverResult::kNotConnected};
  std::uint64_t reads{0};
  std::uint64_t read_errors{0};
  std::uint64_t writes{0};
  std::uint64_t write_errors{0};

  [[nodiscard]] bool ok() const noexcept {
    return connected && last_read == DriverResult::kOk && last_write == DriverResult::kOk;
  }
};

class RobotDriver {
 public:
  virtual ~RobotDriver() = default;

  /// Reads the latest measured state into `out`. On error `out` is left unchanged.
  /// RT-safe: noexcept, no allocation, no lock, bounded time.
  [[nodiscard]] virtual DriverResult read(JointState& out) noexcept = 0;

  /// Sends the command for the coming period. RT-safe like read().
  [[nodiscard]] virtual DriverResult write(const JointCommand& cmd) noexcept = 0;

  /// Link status. RT-safe, and safe to call from any thread.
  [[nodiscard]] virtual DriverStatus status() const noexcept = 0;

 protected:
  RobotDriver() = default;
  RobotDriver(const RobotDriver&) = default;
  RobotDriver& operator=(const RobotDriver&) = default;
  RobotDriver(RobotDriver&&) = default;
  RobotDriver& operator=(RobotDriver&&) = default;
};

[[nodiscard]] const char* to_string(DriverResult result) noexcept;
[[nodiscard]] const char* to_string(CommandMode mode) noexcept;

static_assert(std::is_trivially_copyable_v<JointState>);
static_assert(std::is_trivially_copyable_v<JointCommand>);
static_assert(std::is_standard_layout_v<JointState>);
static_assert(std::is_standard_layout_v<JointCommand>);

}  // namespace rcs::driver
