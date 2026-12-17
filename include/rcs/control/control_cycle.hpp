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
//   RT thread          step()
//   one client thread  submit() (single producer of the request ring) and heartbeat()
//                      (heartbeat() is also safe from other threads)
//   any thread         request_estop(): a counter, outside every queue
//   one planner thread submit_job(), poll_event(), stream()->acquire()/publish() (M5)
//   one monitor thread poll_transition() (single consumer of the transition ring)
//   any thread         snapshot(), last_stop(), state(), metrics rendering
//
// Motion sources:
//   - Jog (M6, motion/jog.hpp): a Move request carries a JogRequest. "Planning" is a one-cycle
//     validation against the velocity limits.
//   - Job (M5): the planner thread sends JobRequest::kStart (-> MoveRequested, Planning), then
//     streams the job's 1 kHz samples through the TrajectoryStream (motion/trajectory_stream.hpp).
//     The first chunk of the job ends Planning (PlanReady); each Moving cycle plays one sample;
//     the job's end marker, once the arm is at rest, gives MotionDone. With no sample available
//     the arm holds the last one: an idle gap if that sample was at rest (between motions),
//     FaultCode::kTrajectoryUnderrun if it was not. Every step of a job is reported back on the
//     event ring (JobEvent). A Stop, EStop, fault or lost heartbeat ends the job (kAborted); its
//     chunks still queued are dropped, a few per cycle.
// Output:
//   - with a TorqueTracker (set_tracker), Moving and Stopping are torque commands from the
//     tracker (computed torque, M5);
//   - otherwise, and always in Idle/Planning/Recovering, a velocity command (CommandMode::
//     kVelocity) with position feedback
//       qd_cmd = qd_ref + accel_feedforward_s * qdd_ref + position_gain * (q_ref - q)
//     clamped to the velocity limits;
//   - the brake in Fault and EStop.
//   The tool output (suction) follows the job's chunks and is kept in every other state, the
//   brake included: an item on the cup stays there.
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
#include "rcs/motion/trajectory_stream.hpp"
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
  /// Job pipeline (M5): chunks in the trajectory pool (power of two), 0 = no job stream.
  std::size_t stream_chunks{0};
  /// Planner -> RT job request ring and RT -> planner event ring capacities (powers of two).
  std::size_t job_request_capacity{64};
  std::size_t event_capacity{1024};
  /// Chunks of ended jobs dropped per cycle at most (bounded work).
  std::uint32_t max_discards_per_cycle{8};

  /// Throws std::invalid_argument on a bad value.
  void validate() const;
};

enum class FaultCode : std::uint8_t {
  kNone = 0,
  kDriverRead,          ///< driver read failed read_error_limit times in a row
  kDriverWrite,         ///< driver write failed write_error_limit times in a row
  kOverrunStorm,        ///< overrun_fault_limit consecutive RT overruns
  kPlantLost,           ///< the driver lost its link (ShmDriver: plant heartbeat stalled; M5)
  kTrajectoryUnderrun,  ///< a job's next sample was missing while the arm was moving (M5)
};
inline constexpr std::size_t kFaultCodeCount = 6;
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

/// The torque law the RT thread runs while a job moves the arm (M5). Implemented outside this
/// library (rcs::jobs::ComputedTorqueTracker, on arm-motion-control's dynamics model), so the
/// control library does not depend on it. Both calls are made from the RT thread only.
class TorqueTracker {
 public:
  virtual ~TorqueTracker() = default;
  /// Joint torques that track `reference` from the measured state. noexcept, no allocation.
  virtual void compute(const motion::Setpoint& reference, const driver::JointState& measured,
                       JointVector& tau) noexcept = 0;
  /// The payload the model should carry from now on (mass 0: none). noexcept, no allocation.
  virtual void set_payload(const motion::PayloadSpec& payload) noexcept = 0;

 protected:
  TorqueTracker() = default;
  TorqueTracker(const TorqueTracker&) = default;
  TorqueTracker& operator=(const TorqueTracker&) = default;
  TorqueTracker(TorqueTracker&&) = default;
  TorqueTracker& operator=(TorqueTracker&&) = default;
};

/// Planner -> RT thread (M5).
struct JobRequest {
  enum class Kind : std::uint8_t {
    kStart,        ///< start job `job_id` (MoveRequested) once Idle; its chunks follow
    kDiscardUpTo,  ///< every job up to `job_id` is cancelled: abort it if active, drop its chunks
  };
  Kind kind{Kind::kStart};
  std::uint64_t job_id{0};
};

enum class JobEventKind : std::uint8_t {
  kStarted,        ///< Planning -> Moving: the first chunk arrived
  kMotionStarted,  ///< first sample of a motion played
  kMotionEnded,    ///< last sample of a motion played
  kToolOn,         ///< suction switched on (a chunk with tool = 1 started)
  kToolOff,        ///< suction switched off
  kDone,           ///< the job ended normally (at rest after its end marker)
  kFailed,         ///< the job ended at its end marker with kChunkJobFailed
  kAborted,        ///< Stop, EStop, fault, heartbeat loss or a discard ended it early
  kRejected,       ///< its kStart was refused (MoveRequested not accepted)
};
[[nodiscard]] const char* to_string(JobEventKind kind) noexcept;

/// RT thread -> planner (M5).
struct JobEvent {
  JobEventKind kind{JobEventKind::kStarted};
  std::uint64_t job_id{0};
  std::uint32_t motion{0};  ///< current motion index
  std::uint64_t cycle{0};
  std::int64_t stamp_ns{0};                   ///< scheduled time of the cycle
  safety::State state{safety::State::kIdle};  ///< state after the event
  JointVector q{};                            ///< measured joint positions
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
  std::uint64_t job_id{0};  ///< job in Planning/Moving, 0 = none (M5)
  std::uint32_t motion{0};  ///< its current motion index
  std::uint8_t tool{0};     ///< suction output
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
  /// Emergency stop from any thread, bypassing every queue: the next cycle fires EStopPressed.
  void request_estop() noexcept { estop_requests_.fetch_add(1, std::memory_order_release); }

  // --- planner thread (M5) --------------------------------------------------------------------
  /// The trajectory pool, or nullptr when config.stream_chunks == 0.
  [[nodiscard]] motion::TrajectoryStream* stream() noexcept { return stream_.get(); }
  /// Queues a job request. Single producer. False if the ring is full.
  bool submit_job(const JobRequest& request) noexcept;
  /// Pops the oldest job event. Single consumer.
  bool poll_event(JobEvent& out) noexcept { return events_.try_pop(out); }
  /// The torque law for Moving and Stopping (nullptr: velocity commands). Set before the RT
  /// thread starts; the tracker must outlive this object.
  void set_tracker(TorqueTracker* tracker) noexcept { tracker_ = tracker; }
  /// Records a client heartbeat now. Any thread.
  void heartbeat() noexcept { watchdog_.beat(); }
  /// Records a heartbeat at a given CLOCK_MONOTONIC time (simulated-time tests).
  void heartbeat_at(std::int64_t now_ns) noexcept { watchdog_.beat_at(now_ns); }

  // --- monitor thread -------------------------------------------------------------------------
  /// Pops the oldest transition record. Single consumer.
  bool poll_transition(TransitionRecord& out) noexcept { return transitions_.try_pop(out); }

  // --- any thread -----------------------------------------------------------------------------
  [[nodiscard]] std::size_t job_request_depth() const noexcept {
    return job_requests_.size_approx();
  }
  [[nodiscard]] std::size_t event_depth() const noexcept { return events_.size_approx(); }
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
  void handle_job_requests() noexcept;
  void discard_ended_chunks() noexcept;
  void advance_stream() noexcept;
  void end_job(JobEventKind kind) noexcept;
  void emit(JobEventKind kind, std::uint64_t job_id) noexcept;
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
  std::atomic<std::uint64_t> estop_requests_{0};
  std::unique_ptr<motion::TrajectoryStream> stream_;
  lockfree::SpscRing<JobRequest> job_requests_;
  lockfree::SpscRing<JobEvent> events_;
  TorqueTracker* tracker_{nullptr};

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
  std::uint64_t estop_seen_{0};

  // Job stream (M5), RT thread only.
  bool streaming_{false};        ///< the motion in Planning/Moving is a job (else a jog)
  std::uint64_t active_job_{0};  ///< the job in Planning/Moving, 0 = none
  std::uint64_t ended_job_{0};   ///< every job id up to this one is over
  const motion::TrajectoryChunk* chunk_{nullptr};  ///< playing (the stream's front)
  std::uint32_t sample_{0};                        ///< next sample in chunk_
  std::uint32_t motion_{0};
  bool in_motion_{false};  ///< a motion started and its last sample is not played yet
  bool job_end_{false};    ///< the end marker was consumed
  bool job_failed_{false};
  JobEventKind job_outcome_{JobEventKind::kAborted};  ///< how the job ends if it leaves Moving
  std::uint8_t tool_{0};
  motion::PayloadSpec payload_{};

  // Pointers to the registry's metric objects (defined in the .cpp; registered in the ctor).
  std::unique_ptr<Metrics> metrics_;
};

/// Enum names for the binary log header ("states=...\nevents=...\n..."), so the replay tool
/// can label its plots from the file alone.
[[nodiscard]] std::string log_metadata();

}  // namespace rcs::control
