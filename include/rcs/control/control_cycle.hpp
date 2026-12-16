// ControlCycle: what the RT thread does every period.
//
//   step(info):
//     1. read      driver.read(state); a failed read (read_error_limit in a row) -> Fault
//     2. timing    OverrunPolicy: N consecutive overruns -> Fault
//     3. requests  drain the request ring (Move / Stop / EStop / Reset) into state-machine events
//     4. watchdog  heartbeat deadline passed while Planning/Moving -> HeartbeatLost
//     5. progress  Planning: validate -> PlanReady/PlanFailed; Moving: done -> MotionDone;
//                  Stopping: at rest -> StopComplete; Recovering: N healthy cycles -> RecoveryDone
//     6. output    setpoint for the (new) state -> velocity command, or the brake in Fault/EStop;
//                  driver.write(cmd); a failed write -> Fault
//     7. stop      a running stop (controlled or brake) that reached standstill is measured
//     8. publish   metrics (atomics), snapshot (Seqlock), transitions (SPSC ring), log record
//
// Everything in step() is noexcept and allocation-free: the rings, seqlocks and metric objects
// are created in the constructor. The fault-injection tests run it inside RtThread with the
// allocation guard armed.
//
// Threads:
//   RT thread         step()
//   one client thread submit() (single producer of the request ring) and heartbeat()
//                     (heartbeat() is also safe from other threads)
//   one monitor thread poll_transition() (single consumer of the transition ring)
//   any thread        snapshot(), last_stop(), state(), metrics rendering
//
// Motion source: until M5 streams planned trajectories, a Move request carries a JogRequest
// (motion/jog.hpp). "Planning" is then just validation against the velocity limits, done in one
// cycle. The output is a velocity command (CommandMode::kVelocity) with position feedback
//   qd_cmd = qd_ref + accel_feedforward_s * qdd_ref + position_gain * (q_ref - q)
// clamped to the velocity limits. M5 replaces this with computed-torque control in torque mode.
#pragma once

#include <atomic>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include "rcs/driver/robot_driver.hpp"
#include "rcs/lockfree/seqlock.hpp"
#include "rcs/lockfree/spsc_ring.hpp"
#include "rcs/motion/jog.hpp"
#include "rcs/motion/setpoint.hpp"
#include "rcs/rt/rt_thread.hpp"
#include "rcs/safety/overrun_policy.hpp"
#include "rcs/safety/state_machine.hpp"
#include "rcs/safety/stop_generator.hpp"
#include "rcs/safety/watchdog.hpp"

namespace rcs::obs {
class BinaryLogger;
class Counter;
class Gauge;
class MetricsRegistry;
}  // namespace rcs::obs

namespace rcs::control {

using driver::JointVector;
using driver::kNumJoints;

struct ControlConfig {
  /// Joint velocity limits, rad/s (UR5e: 180 deg/s on every joint).
  JointVector velocity_limit{3.14159, 3.14159, 3.14159, 3.14159, 3.14159, 3.14159};
  /// Joint acceleration limits for motions and for the controlled stop, rad/s².
  JointVector accel_limit{10.0, 10.0, 10.0, 15.0, 15.0, 15.0};
  /// Torque the drive may use in normal operation, N·m.
  JointVector tau_limit{150.0, 150.0, 150.0, 28.0, 28.0, 28.0};
  /// Torque limit of the EStop / fault brake, N·m.
  JointVector brake_tau_limit{75.0, 75.0, 75.0, 14.0, 14.0, 14.0};
  /// Position feedback gain, 1/s.
  double position_gain{20.0};
  /// Acceleration feed-forward, s: the drive velocity loop's time constant (FakeDriver: 1/200).
  double accel_feedforward_s{0.005};
  /// Every |qd_i| below this counts as standstill, rad/s.
  double standstill_velocity{0.01};
  /// Heartbeat watchdog timeout, ns.
  std::int64_t heartbeat_timeout_ns{100'000'000};
  /// Consecutive RT overruns that trigger a Fault (0 = never).
  std::uint32_t overrun_fault_limit{5};
  /// Consecutive failed driver reads / writes that trigger a Fault (>= 1).
  std::uint32_t read_error_limit{1};
  std::uint32_t write_error_limit{1};
  /// Healthy cycles (link ok, at rest, no overrun) Recovering needs before RecoveryDone.
  std::uint32_t recovery_cycles{100};
  /// Longest accepted jog cruise, s.
  double max_jog_cruise_s{60.0};
  /// Request ring capacity (power of two) and the most requests handled per cycle.
  std::size_t request_capacity{64};
  std::uint32_t max_requests_per_cycle{4};
  /// Transition ring capacity (power of two).
  std::size_t transition_capacity{256};

  /// Throws std::invalid_argument on a bad value.
  void validate() const;
};

enum class FaultCode : std::uint8_t {
  kNone = 0,
  kDriverRead,    ///< driver read failed read_error_limit times in a row
  kDriverWrite,   ///< driver write failed write_error_limit times in a row
  kOverrunStorm,  ///< overrun_fault_limit consecutive RT overruns
  // A lost plant (M3 ShmDriver: kNotConnected) is reported as kDriverRead; there is no
  // kPlantLost yet. M5: kCollision, kTrackingError.
};
inline constexpr std::size_t kFaultCodeCount = 4;
[[nodiscard]] const char* to_string(FaultCode code) noexcept;

enum class RequestKind : std::uint8_t { kMove = 0, kStop, kEStop, kReset };
inline constexpr std::size_t kRequestKindCount = 4;
[[nodiscard]] const char* to_string(RequestKind kind) noexcept;

/// A client request, passed to the RT thread through the request ring.
struct ControlRequest {
  RequestKind kind{RequestKind::kStop};
  std::uint64_t id{0};       ///< caller's request id, echoed in TransitionRecord
  motion::JogRequest jog{};  ///< kMove only
};

/// One fired event, accepted or rejected (RT -> monitor thread).
struct TransitionRecord {
  std::uint64_t cycle{0};
  std::int64_t stamp_ns{0};  ///< scheduled time of the cycle
  std::uint64_t request_id{0};
  safety::Event event{safety::Event::kReset};
  safety::State from{safety::State::kIdle};
  safety::State to{safety::State::kIdle};
  safety::Outcome outcome{safety::Outcome::kNotAllowed};
  std::uint8_t failed_guards{0};
  FaultCode fault{FaultCode::kNone};
};

enum class StopKind : std::uint8_t {
  kControlled = 0,  ///< Stopping: synchronised deceleration within the acceleration limits
  kBrake,           ///< EStop or Fault: zero-velocity command with the brake torque limit
};

/// Measurement of one stop, from the cycle it was triggered to the first cycle at standstill.
/// Times are on the RT loop's scheduled-time grid (CLOCK_MONOTONIC).
struct StopReport {
  std::uint64_t sequence{0};  ///< 1, 2, ... (0 = no stop yet)
  StopKind kind{StopKind::kControlled};
  safety::State state{safety::State::kStopping};  ///< state that performed the stop
  safety::Event cause{safety::Event::kStopRequested};
  std::uint64_t trigger_cycle{0};
  std::uint64_t end_cycle{0};
  std::int64_t trigger_ns{0};
  std::int64_t end_ns{0};
  std::int64_t last_heartbeat_ns{safety::HeartbeatWatchdog::kNever};
  JointVector q_trigger{};
  JointVector qd_trigger{};
  JointVector q_end{};
  /// Controlled stop only: T = max |qd_i| / a_i and |qd_i| T / 2. NaN for a brake stop (that
  /// depends on the drive's inertia, which the controller does not know).
  double planned_duration_s{std::numeric_limits<double>::quiet_NaN()};
  JointVector planned_distance{};

  [[nodiscard]] double duration_s() const noexcept {
    return static_cast<double>(end_ns - trigger_ns) * 1e-9;
  }
  /// Largest |q_end_i - q_trigger_i|, rad.
  [[nodiscard]] double max_distance_rad() const noexcept;
  /// Largest |qd_trigger_i|, rad/s.
  [[nodiscard]] double peak_speed_rad_s() const noexcept;
};

/// State published every cycle (Seqlock): what M4's state stream will send.
struct ControlSnapshot {
  std::uint64_t cycle{0};
  std::int64_t stamp_ns{0};
  std::int64_t heartbeat_age_ns{-1};
  safety::State state{safety::State::kIdle};
  FaultCode fault{FaultCode::kNone};  ///< latched fault (cleared by RecoveryDone)
  driver::CommandMode mode{driver::CommandMode::kVelocity};
  bool stop_in_progress{false};
  std::uint32_t consecutive_overruns{0};
  JointVector q{};
  JointVector qd{};
  JointVector tau{};
  JointVector q_ref{};
  JointVector qd_ref{};
  JointVector cmd{};
};

class ControlCycle {
 public:
  /// Registers this cycle's metrics in `metrics` (which must not render after this object is
  /// destroyed). `logger` may be null; if given, step() queues one LogRecord per cycle.
  /// Throws std::invalid_argument on a bad config or duplicate metric names.
  ControlCycle(ControlConfig config, driver::RobotDriver& driver, obs::MetricsRegistry& metrics,
               obs::BinaryLogger* logger = nullptr);

  ControlCycle(const ControlCycle&) = delete;
  ControlCycle& operator=(const ControlCycle&) = delete;
  ControlCycle(ControlCycle&&) = delete;
  ControlCycle& operator=(ControlCycle&&) = delete;
  ~ControlCycle();

  // --- RT thread ------------------------------------------------------------------------------
  /// One control period. noexcept, no allocation, bounded time.
  rt::CycleResult step(const rt::CycleInfo& info) noexcept;

  // --- client thread --------------------------------------------------------------------------
  /// Queues a request for the RT thread. Single producer. Returns false if the ring is full.
  bool submit(const ControlRequest& request) noexcept;
  /// Records a client heartbeat now. Any thread.
  void heartbeat() noexcept { watchdog_.beat(); }
  /// Records a heartbeat at a given CLOCK_MONOTONIC time (simulated-time tests).
  void heartbeat_at(std::int64_t now_ns) noexcept { watchdog_.beat_at(now_ns); }

  // --- monitor thread -------------------------------------------------------------------------
  /// Pops the oldest transition record. Single consumer.
  bool poll_transition(TransitionRecord& out) noexcept { return transitions_.try_pop(out); }

  // --- any thread -----------------------------------------------------------------------------
  [[nodiscard]] safety::State state() const noexcept {
    return state_pub_.load(std::memory_order_relaxed);
  }
  [[nodiscard]] ControlSnapshot snapshot() const noexcept { return snapshot_.load(); }
  /// The most recent completed stop (sequence 0 if none yet).
  [[nodiscard]] StopReport last_stop() const noexcept { return last_stop_.load(); }
  [[nodiscard]] std::int64_t last_heartbeat_ns() const noexcept { return watchdog_.last_beat_ns(); }
  [[nodiscard]] const ControlConfig& config() const noexcept { return config_; }
  [[nodiscard]] std::size_t request_depth() const noexcept { return requests_.size_approx(); }
  [[nodiscard]] std::size_t transition_depth() const noexcept { return transitions_.size_approx(); }

 private:
  struct Metrics;

  safety::FireResult fire(safety::Event event, std::uint64_t request_id = 0,
                          FaultCode fault = FaultCode::kNone) noexcept;
  void on_enter(safety::State to, safety::State from, safety::Event event) noexcept;
  void detect_fault(FaultCode code) noexcept;
  void handle_request(const ControlRequest& request) noexcept;
  void progress() noexcept;
  void compute_command() noexcept;
  void begin_stop(StopKind kind, safety::State state, safety::Event cause) noexcept;
  void track_stop() noexcept;
  void publish() noexcept;
  [[nodiscard]] bool standstill() const noexcept;
  [[nodiscard]] double seconds_since(std::int64_t start_ns) const noexcept {
    return static_cast<double>(info_.scheduled_ns - start_ns) * 1e-9;
  }

  ControlConfig config_;
  driver::RobotDriver& driver_;
  obs::BinaryLogger* logger_;

  // Cross-thread channels (created here, never reallocated).
  lockfree::SpscRing<ControlRequest> requests_;
  lockfree::SpscRing<TransitionRecord> transitions_;
  lockfree::Seqlock<ControlSnapshot> snapshot_;
  lockfree::Seqlock<StopReport> last_stop_;
  std::atomic<safety::State> state_pub_{safety::State::kIdle};
  safety::HeartbeatWatchdog watchdog_;

  // RT-thread state.
  safety::StateMachine machine_;
  safety::OverrunPolicy overrun_;
  safety::StopGenerator stop_;
  motion::JogProfile jog_;
  motion::JogRequest pending_jog_{};
  rt::CycleInfo info_{};
  driver::JointState measured_{};
  motion::Setpoint setpoint_{};
  driver::JointCommand command_{};
  JointVector hold_q_{};
  bool hold_valid_{false};
  bool last_read_ok_{false};
  bool last_write_ok_{true};
  std::uint32_t read_errors_in_row_{0};
  std::uint32_t write_errors_in_row_{0};
  std::uint32_t healthy_cycles_{0};
  std::int64_t motion_start_ns_{0};
  std::int64_t stop_start_ns_{0};
  FaultCode latched_fault_{FaultCode::kNone};
  StopReport active_stop_{};
  bool stop_active_{false};
  std::uint64_t stop_sequence_{0};
  std::uint32_t flags_{0};
  std::uint8_t last_event_{0xFF};
  safety::State published_state_{safety::State::kIdle};
  double tracking_error_{0.0};

  // Pointers to the registry's metric objects (defined in the .cpp; registered in the ctor).
  std::unique_ptr<Metrics> metrics_;
};

/// Enum names for the binary log header ("states=...\nevents=...\n..."), so the replay tool
/// can label its plots from the file alone.
[[nodiscard]] std::string log_metadata();

}  // namespace rcs::control
