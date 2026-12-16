// FakeDriver: an in-process 6-joint plant, so the server runs end to end before M3's MuJoCo
// plant exists.
//
// Each joint is a double integrator with inertia I:  I * q'' = tau.
//   kVelocity mode: the "drive" runs a proportional velocity loop,
//                   tau = I * velocity_gain * (qd_cmd - qd)
//   kTorque mode:   tau = tau_cmd
// In both modes tau is clamped to ±min(cmd.tau_limit, tau_max): this is how the brake command
// (zero velocity, limited torque) is expressed.
//
// Time: every read() first advances the plant by one fixed step dt_s with the last command
// written, then returns the new sample (semi-implicit Euler: qd += q'' dt; q += qd dt). So the
// plant is cycle-synchronous: it advances one step per RT cycle, whatever the wall clock does.
// That makes tests deterministic. A real plant keeps moving during a skipped period; M3's
// MuJoCo plant steps on its own clock.
//
// Fault injection (any thread, takes effect from the next cycle): read errors, write errors, and
// a busy-wait inside read() that makes the RT cycle overrun.
#pragma once

#include <atomic>
#include <cstdint>

#include "rcs/driver/robot_driver.hpp"
#include "rcs/lockfree/seqlock.hpp"

namespace rcs::driver {

struct FakeDriverConfig {
  /// Plant time step per read(), s. Match the RT period.
  double dt_s{0.001};
  /// Joint inertia, kg·m² (> 0). Roughly a UR5e-sized arm seen from each joint.
  JointVector inertia{2.0, 2.0, 1.0, 0.1, 0.1, 0.05};
  /// Hardware torque limit, N·m (UR5e: 150 N·m on the three large joints, 28 N·m on the wrist).
  JointVector tau_max{150.0, 150.0, 150.0, 28.0, 28.0, 28.0};
  /// Bandwidth of the drive's velocity loop, 1/s. velocity_gain * dt_s must be < 1.
  double velocity_gain{200.0};
  /// Initial joint positions, rad.
  JointVector q0{};

  /// Throws std::invalid_argument on a bad value.
  void validate() const;
};

class FakeDriver final : public RobotDriver {
 public:
  explicit FakeDriver(FakeDriverConfig config = {});

  /// Advances the plant by dt_s with the last command, then samples it.
  [[nodiscard]] DriverResult read(JointState& out) noexcept override;
  /// Stores the command; it acts from the next read() on.
  [[nodiscard]] DriverResult write(const JointCommand& cmd) noexcept override;
  [[nodiscard]] DriverStatus status() const noexcept override;

  // --- fault injection (any thread) ---------------------------------------------------------
  /// While set, read() returns kReadFailed (the plant still moves: the robot does not stop
  /// because our bus did).
  void inject_read_error(bool on) noexcept { read_error_.store(on, std::memory_order_relaxed); }
  /// While set, write() returns kWriteFailed and the drive keeps its previous command.
  void inject_write_error(bool on) noexcept { write_error_.store(on, std::memory_order_relaxed); }
  /// read() busy-waits this long (0 = off): a slow bus that makes the RT cycle overrun.
  void inject_read_delay_ns(std::int64_t ns) noexcept {
    read_delay_ns_.store(ns, std::memory_order_relaxed);
  }

  // --- observation (any thread) -------------------------------------------------------------
  /// The plant's true state after the latest step, including during injected read errors.
  [[nodiscard]] JointState plant_state() const noexcept { return published_.load(); }
  /// The last command accepted by write().
  [[nodiscard]] JointCommand last_command() const noexcept { return published_cmd_.load(); }
  [[nodiscard]] const FakeDriverConfig& config() const noexcept { return config_; }

 private:
  void step() noexcept;

  FakeDriverConfig config_;
  // Owned by the RT thread (read/write callers).
  JointState plant_{};
  JointCommand command_{};  // default: velocity mode, zero torque limit (no torque)

  lockfree::Seqlock<JointState> published_;
  lockfree::Seqlock<JointCommand> published_cmd_;

  std::atomic<bool> read_error_{false};
  std::atomic<bool> write_error_{false};
  std::atomic<std::int64_t> read_delay_ns_{0};

  std::atomic<DriverResult> last_read_{DriverResult::kOk};
  std::atomic<DriverResult> last_write_{DriverResult::kOk};
  std::atomic<std::uint64_t> reads_{0};
  std::atomic<std::uint64_t> read_errors_{0};
  std::atomic<std::uint64_t> writes_{0};
  std::atomic<std::uint64_t> write_errors_{0};
};

}  // namespace rcs::driver
