#include "rcs/control/control_cycle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

#include "rcs/obs/binary_logger.hpp"
#include "rcs/obs/log_record.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/clock.hpp"

namespace rcs::control {

using safety::Event;
using safety::Outcome;
using safety::State;

namespace {

constexpr std::uint8_t kNoEvent = 0xFF;

template <typename E>
constexpr std::size_t idx(E e) noexcept {
  return static_cast<std::size_t>(e);
}

void check_vector(const JointVector& v, const char* what, bool allow_zero) {
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    if (!std::isfinite(v[i]) || v[i] < 0.0 || (!allow_zero && v[i] == 0.0)) {
      throw std::invalid_argument(std::string("ControlConfig: ") + what + "[" + std::to_string(i) +
                                  "] must be " + (allow_zero ? ">= 0" : "> 0") + " and finite");
    }
  }
}

bool power_of_two(std::size_t n) {
  return n >= 2 && (n & (n - 1U)) == 0;
}

}  // namespace

// ------------------------------------------------------------------------------------------------
// Names and small helpers
// ------------------------------------------------------------------------------------------------

const char* to_string(FaultCode code) noexcept {
  switch (code) {
    case FaultCode::kNone:
      return "none";
    case FaultCode::kDriverRead:
      return "driver_read";
    case FaultCode::kDriverWrite:
      return "driver_write";
    case FaultCode::kOverrunStorm:
      return "overrun_storm";
    case FaultCode::kPlantLost:
      return "plant_lost";
    case FaultCode::kTrajectoryUnderrun:
      return "trajectory_underrun";
  }
  return "unknown";
}

const char* to_string(JobEventKind kind) noexcept {
  switch (kind) {
    case JobEventKind::kStarted:
      return "started";
    case JobEventKind::kMotionStarted:
      return "motion_started";
    case JobEventKind::kMotionEnded:
      return "motion_ended";
    case JobEventKind::kToolOn:
      return "tool_on";
    case JobEventKind::kToolOff:
      return "tool_off";
    case JobEventKind::kDone:
      return "done";
    case JobEventKind::kFailed:
      return "failed";
    case JobEventKind::kAborted:
      return "aborted";
    case JobEventKind::kRejected:
      return "rejected";
  }
  return "unknown";
}

const char* to_string(RequestKind kind) noexcept {
  switch (kind) {
    case RequestKind::kMove:
      return "move";
    case RequestKind::kStop:
      return "stop";
    case RequestKind::kEStop:
      return "estop";
    case RequestKind::kReset:
      return "reset";
  }
  return "unknown";
}

double StopReport::max_distance_rad() const noexcept {
  double d = 0.0;
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    d = std::max(d, std::abs(q_end[i] - q_trigger[i]));
  }
  return d;
}

double StopReport::peak_speed_rad_s() const noexcept {
  double v = 0.0;
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    v = std::max(v, std::abs(qd_trigger[i]));
  }
  return v;
}

void ControlConfig::validate() const {
  check_vector(velocity_limit, "velocity_limit", false);
  check_vector(accel_limit, "accel_limit", false);
  check_vector(tau_limit, "tau_limit", true);
  check_vector(brake_tau_limit, "brake_tau_limit", true);
  if (!(position_gain >= 0.0) || !std::isfinite(position_gain)) {
    throw std::invalid_argument("ControlConfig: position_gain must be >= 0");
  }
  if (!(accel_feedforward_s >= 0.0) || !std::isfinite(accel_feedforward_s)) {
    throw std::invalid_argument("ControlConfig: accel_feedforward_s must be >= 0");
  }
  if (!(standstill_velocity > 0.0) || !std::isfinite(standstill_velocity)) {
    throw std::invalid_argument("ControlConfig: standstill_velocity must be > 0");
  }
  if (heartbeat_timeout_ns <= 0) {
    throw std::invalid_argument("ControlConfig: heartbeat_timeout_ns must be > 0");
  }
  if (read_error_limit == 0 || write_error_limit == 0) {
    throw std::invalid_argument("ControlConfig: read/write error limits must be >= 1");
  }
  if (!(max_jog_cruise_s >= 0.0)) {
    throw std::invalid_argument("ControlConfig: max_jog_cruise_s must be >= 0");
  }
  if (!power_of_two(request_capacity) || !power_of_two(transition_capacity) ||
      !power_of_two(job_request_capacity) || !power_of_two(event_capacity)) {
    throw std::invalid_argument("ControlConfig: ring capacities must be powers of two >= 2");
  }
  if (stream_chunks != 0 && !power_of_two(stream_chunks)) {
    throw std::invalid_argument("ControlConfig: stream_chunks must be 0 or a power of two >= 2");
  }
  if (max_discards_per_cycle == 0) {
    throw std::invalid_argument("ControlConfig: max_discards_per_cycle must be >= 1");
  }
  if (max_requests_per_cycle == 0) {
    throw std::invalid_argument("ControlConfig: max_requests_per_cycle must be >= 1");
  }
}

std::string log_metadata() {
  std::string out = "states=";
  for (std::size_t s = 0; s < safety::kStateCount; ++s) {
    out += (s == 0 ? "" : ",");
    out += safety::to_string(static_cast<State>(s));
  }
  out += "\nevents=";
  for (std::size_t e = 0; e < safety::kEventCount; ++e) {
    out += (e == 0 ? "" : ",");
    out += safety::to_string(static_cast<Event>(e));
  }
  out += "\nfaults=";
  for (std::size_t f = 0; f < kFaultCodeCount; ++f) {
    out += (f == 0 ? "" : ",");
    out += to_string(static_cast<FaultCode>(f));
  }
  out += "\nmodes=velocity,torque\nflags=";
  out += obs::kLogFlagNames;
  out += '\n';
  return out;
}

// ------------------------------------------------------------------------------------------------
// Metrics: pointers into the registry, resolved once in the constructor.
// ------------------------------------------------------------------------------------------------

struct ControlCycle::Metrics {
  std::array<obs::Gauge*, safety::kStateCount> state{};
  obs::Gauge* state_code{nullptr};
  obs::Counter* transitions{nullptr};
  std::array<obs::Counter*, 3> rejected{};  // indexed by Outcome (kAccepted unused)
  std::array<obs::Counter*, kFaultCodeCount> faults{};
  std::array<obs::Counter*, kRequestKindCount> requests{};
  obs::Counter* requests_dropped{nullptr};
  obs::Counter* transitions_dropped{nullptr};
  obs::Counter* heartbeat_losses{nullptr};
  obs::Counter* read_errors{nullptr};
  obs::Counter* write_errors{nullptr};
  std::array<obs::Counter*, 2> stops{};
  obs::Gauge* consecutive_overruns{nullptr};
  obs::Gauge* tracking_error{nullptr};
  obs::Gauge* last_stop_duration{nullptr};
  obs::Gauge* last_stop_distance{nullptr};
  // Job stream (M5).
  obs::Counter* samples_played{nullptr};
  obs::Counter* starved_cycles{nullptr};
  obs::Counter* chunks_discarded{nullptr};
  obs::Counter* events_dropped{nullptr};
  obs::Counter* job_requests_dropped{nullptr};
  std::array<obs::Counter*, 9> jobs{};  // indexed by JobEventKind (end kinds only)
};

ControlCycle::ControlCycle(ControlConfig config, driver::RobotDriver& driver,
                           obs::MetricsRegistry& registry, obs::BinaryLogger* logger)
    : config_((config.validate(), config)),
      driver_(driver),
      logger_(logger),
      requests_(config_.request_capacity),
      transitions_(config_.transition_capacity),
      watchdog_(config_.heartbeat_timeout_ns),
      stream_(config_.stream_chunks == 0
                  ? nullptr
                  : std::make_unique<motion::TrajectoryStream>(config_.stream_chunks)),
      job_requests_(config_.job_request_capacity),
      events_(config_.event_capacity),
      overrun_(config_.overrun_fault_limit),
      metrics_(std::make_unique<Metrics>()) {
  Metrics& m = *metrics_;
  for (std::size_t s = 0; s < safety::kStateCount; ++s) {
    m.state[s] = &registry.gauge("rcs_state", "1 for the current safety state, 0 for the others.",
                                 {{"state", safety::to_string(static_cast<State>(s))}});
  }
  m.state[idx(State::kIdle)]->set(1.0);
  m.state_code = &registry.gauge(
      "rcs_state_code",
      "Current safety state as a number: 0 Idle, 1 Planning, 2 Moving, 3 Stopping, 4 Fault, "
      "5 EStop, 6 Recovering.");
  m.transitions =
      &registry.counter("rcs_state_transitions_total", "Accepted state-machine transitions.");
  const char* rejected_help = "State-machine events rejected, by reason.";
  m.rejected[idx(Outcome::kNotAllowed)] =
      &registry.counter("rcs_events_rejected_total", rejected_help, {{"reason", "not_allowed"}});
  m.rejected[idx(Outcome::kGuardFailed)] =
      &registry.counter("rcs_events_rejected_total", rejected_help, {{"reason", "guard_failed"}});
  for (std::size_t f = 1; f < kFaultCodeCount; ++f) {
    m.faults[f] = &registry.counter("rcs_faults_total", "Faults detected, by cause.",
                                    {{"reason", to_string(static_cast<FaultCode>(f))}});
  }
  for (std::size_t k = 0; k < kRequestKindCount; ++k) {
    m.requests[k] =
        &registry.counter("rcs_requests_total", "Client requests handled by the RT loop.",
                          {{"kind", to_string(static_cast<RequestKind>(k))}});
  }
  m.requests_dropped = &registry.counter("rcs_requests_dropped_total",
                                         "Requests refused because the request ring was full.");
  m.transitions_dropped =
      &registry.counter("rcs_transition_records_dropped_total",
                        "Transition records dropped because the transition ring was full.");
  m.heartbeat_losses = &registry.counter("rcs_heartbeat_losses_total",
                                         "Heartbeat deadlines missed while supervised.");
  const char* driver_help = "Failed driver operations.";
  m.read_errors = &registry.counter("rcs_driver_errors_total", driver_help, {{"op", "read"}});
  m.write_errors = &registry.counter("rcs_driver_errors_total", driver_help, {{"op", "write"}});
  const char* stops_help = "Completed stops (controlled = Stopping, brake = EStop/Fault).";
  m.stops[idx(StopKind::kControlled)] =
      &registry.counter("rcs_stops_total", stops_help, {{"kind", "controlled"}});
  m.stops[idx(StopKind::kBrake)] =
      &registry.counter("rcs_stops_total", stops_help, {{"kind", "brake"}});
  m.consecutive_overruns =
      &registry.gauge("rcs_loop_consecutive_overruns", "Current run of consecutive RT overruns.");
  m.tracking_error = &registry.gauge("rcs_tracking_error_rad",
                                     "Largest |q_ref - q| over the joints in the latest cycle.");
  m.last_stop_duration = &registry.gauge("rcs_last_stop_duration_seconds",
                                         "Trigger-to-standstill time of the latest stop.");
  m.last_stop_distance =
      &registry.gauge("rcs_last_stop_distance_rad", "Largest joint travel during the latest stop.");
  m.samples_played = &registry.counter("rcs_stream_samples_total",
                                       "Trajectory samples played from the job stream.");
  m.starved_cycles = &registry.counter(
      "rcs_stream_starved_cycles_total",
      "Moving cycles of a job with no sample to play (the arm held its last, resting sample).");
  m.chunks_discarded = &registry.counter("rcs_stream_chunks_discarded_total",
                                         "Chunks of ended jobs dropped without playing.");
  m.events_dropped = &registry.counter("rcs_job_events_dropped_total",
                                       "Job events lost because the event ring was full.");
  m.job_requests_dropped = &registry.counter("rcs_job_requests_dropped_total",
                                             "Job requests refused because the job ring was full.");
  for (const JobEventKind kind : {JobEventKind::kDone, JobEventKind::kFailed,
                                  JobEventKind::kAborted, JobEventKind::kRejected}) {
    m.jobs[idx(kind)] = &registry.counter("rcs_jobs_total", "Jobs ended, by outcome.",
                                          {{"outcome", to_string(kind)}});
  }

  registry.gauge_fn("rcs_heartbeat_age_seconds",
                    "Time since the last client heartbeat (-1 = none yet).", {}, [this] {
                      const std::int64_t age = watchdog_.age_ns(rt::now_ns());
                      return age < 0 ? -1.0 : static_cast<double>(age) * 1e-9;
                    });
  registry.gauge("rcs_heartbeat_timeout_seconds", "Heartbeat watchdog timeout.")
      .set(static_cast<double>(config_.heartbeat_timeout_ns) * 1e-9);
  registry
      .gauge("rcs_overrun_fault_limit",
             "Consecutive RT overruns that trigger a fault (0 = disabled).")
      .set(static_cast<double>(config_.overrun_fault_limit));
  registry.gauge_fn("rcs_queue_depth", obs::kQueueDepthHelp, {{"queue", "requests"}},
                    [this] { return static_cast<double>(request_depth()); });
  registry.gauge_fn("rcs_queue_depth", obs::kQueueDepthHelp, {{"queue", "transitions"}},
                    [this] { return static_cast<double>(transition_depth()); });
  registry.gauge("rcs_queue_capacity", obs::kQueueCapacityHelp, {{"queue", "requests"}})
      .set(static_cast<double>(requests_.capacity()));
  registry.gauge("rcs_queue_capacity", obs::kQueueCapacityHelp, {{"queue", "transitions"}})
      .set(static_cast<double>(transitions_.capacity()));
  if (stream_ != nullptr) {
    registry.gauge_fn("rcs_queue_depth", obs::kQueueDepthHelp, {{"queue", "stream_chunks"}},
                      [this] { return static_cast<double>(stream_->queued()); });
    registry.gauge("rcs_queue_capacity", obs::kQueueCapacityHelp, {{"queue", "stream_chunks"}})
        .set(static_cast<double>(stream_->capacity()));
    registry.gauge_fn("rcs_queue_depth", obs::kQueueDepthHelp, {{"queue", "job_events"}},
                      [this] { return static_cast<double>(event_depth()); });
    registry.gauge("rcs_queue_capacity", obs::kQueueCapacityHelp, {{"queue", "job_events"}})
        .set(static_cast<double>(events_.capacity()));
  }

  snapshot_.store(ControlSnapshot{});
}

ControlCycle::~ControlCycle() = default;

// ------------------------------------------------------------------------------------------------
// Client side
// ------------------------------------------------------------------------------------------------

bool ControlCycle::submit(const ControlRequest& request) noexcept {
  if (requests_.try_push(request)) {
    return true;
  }
  metrics_->requests_dropped->inc();
  return false;
}

bool ControlCycle::submit_job(const JobRequest& request) noexcept {
  if (job_requests_.try_push(request)) {
    return true;
  }
  metrics_->job_requests_dropped->inc();
  return false;
}

// ------------------------------------------------------------------------------------------------
// RT side
// ------------------------------------------------------------------------------------------------

bool ControlCycle::standstill() const noexcept {
  if (!last_read_ok_) {
    return false;  // the sample is stale: we do not know
  }
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    if (!(std::abs(measured_.qd[i]) < config_.standstill_velocity)) {
      return false;
    }
  }
  return true;
}

safety::FireResult ControlCycle::fire(Event event, std::uint64_t request_id,
                                      FaultCode fault) noexcept {
  const safety::GuardInputs guards{last_read_ok_ && last_write_ok_, standstill()};
  const safety::FireResult result = machine_.fire(event, guards);
  last_event_ = static_cast<std::uint8_t>(event);

  TransitionRecord record;
  record.cycle = info_.cycle;
  record.stamp_ns = info_.scheduled_ns;
  record.request_id = request_id;
  record.event = event;
  record.from = result.from;
  record.to = result.to;
  record.outcome = result.outcome;
  record.failed_guards = result.failed_guards;
  record.fault = fault;
  if (!transitions_.try_push(record)) {
    metrics_->transitions_dropped->inc();
  }

  if (result.accepted()) {
    flags_ |= obs::kFlagTransition;
    metrics_->transitions->inc();
    on_enter(result.to, result.from, event);
  } else {
    flags_ |= obs::kFlagRejected;
    metrics_->rejected[idx(result.outcome)]->inc();
  }
  return result;
}

void ControlCycle::begin_stop(StopKind kind, State state, Event cause) noexcept {
  active_stop_ = StopReport{};
  active_stop_.kind = kind;
  active_stop_.state = state;
  active_stop_.cause = cause;
  active_stop_.trigger_cycle = info_.cycle;
  active_stop_.trigger_ns = info_.scheduled_ns;
  active_stop_.last_heartbeat_ns = watchdog_.last_beat_ns();
  active_stop_.q_trigger = measured_.q;
  active_stop_.qd_trigger = measured_.qd;
  if (kind == StopKind::kControlled) {
    active_stop_.planned_duration_s = stop_.duration();
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      active_stop_.planned_distance[i] = std::abs(stop_.final_position()[i] - measured_.q[i]);
    }
  }
  stop_active_ = true;
}

void ControlCycle::emit(JobEventKind kind, std::uint64_t job_id) noexcept {
  JobEvent ev;
  ev.kind = kind;
  ev.job_id = job_id;
  ev.motion = motion_;
  ev.cycle = info_.cycle;
  ev.stamp_ns = info_.scheduled_ns;
  ev.state = machine_.state();
  ev.q = measured_.q;
  if (!events_.try_push(ev)) {
    metrics_->events_dropped->inc();
  }
}

void ControlCycle::end_job(JobEventKind kind) noexcept {
  if (chunk_ != nullptr) {
    stream_->release_front();  // chunk_ is the stream's front
    chunk_ = nullptr;
  }
  if (metrics_->jobs[idx(kind)] != nullptr) {
    metrics_->jobs[idx(kind)]->inc();
  }
  emit(kind, active_job_);
  ended_job_ = std::max(ended_job_, active_job_);
  streaming_ = false;
  active_job_ = 0;
  in_motion_ = false;
  job_end_ = false;
  job_failed_ = false;
  job_outcome_ = JobEventKind::kAborted;
}

void ControlCycle::on_enter(State to, State from, Event event) noexcept {
  if (streaming_ && to != State::kPlanning && to != State::kMoving) {
    end_job(job_outcome_);  // kDone/kFailed if progress() set it, else kAborted
  }
  switch (to) {
    case State::kIdle:
      hold_q_ = measured_.q;
      watchdog_.disarm();
      if (from == State::kRecovering) {
        latched_fault_ = FaultCode::kNone;
      }
      break;
    case State::kPlanning:
      watchdog_.arm(info_.wake_ns);
      break;
    case State::kMoving:
      motion_start_ns_ = info_.scheduled_ns;
      if (streaming_) {
        emit(JobEventKind::kStarted, active_job_);
      } else {
        jog_.start(hold_q_, pending_jog_, config_.accel_limit);
      }
      break;
    case State::kStopping:
      // Joint-space stop from the measured state. Not path-exact, also for a streamed job (M5):
      // stopping along the planned path is a known gap.
      stop_.start(measured_.q, measured_.qd, config_.accel_limit);
      stop_start_ns_ = info_.scheduled_ns;
      watchdog_.disarm();
      begin_stop(StopKind::kControlled, to, event);
      break;
    case State::kFault:
    case State::kEStop:
      watchdog_.disarm();
      if (!standstill() || safety::is_motion_state(from) || stop_active_) {
        begin_stop(StopKind::kBrake, to, event);
      }
      break;
    case State::kRecovering:
      overrun_.reset();
      read_errors_in_row_ = 0;
      write_errors_in_row_ = 0;
      healthy_cycles_ = 0;
      hold_q_ = measured_.q;
      break;
  }
}

void ControlCycle::detect_fault(FaultCode code) noexcept {
  metrics_->faults[idx(code)]->inc();
  if (fire(Event::kFaultDetected, 0, code).accepted()) {
    latched_fault_ = code;
  }
}

void ControlCycle::handle_request(const ControlRequest& request) noexcept {
  flags_ |= obs::kFlagRequest;
  if (idx(request.kind) < kRequestKindCount) {
    metrics_->requests[idx(request.kind)]->inc();
  }
  switch (request.kind) {
    case RequestKind::kMove:
      if (machine_.state() == State::kIdle) {
        pending_jog_ = request.jog;  // only an accepted MoveRequested may replace the plan
      }
      fire(Event::kMoveRequested, request.id);
      break;
    case RequestKind::kStop:
      fire(Event::kStopRequested, request.id);
      break;
    case RequestKind::kEStop:
      fire(Event::kEStopPressed, request.id);
      break;
    case RequestKind::kReset:
      fire(Event::kReset, request.id);
      break;
  }
}

void ControlCycle::handle_job_requests() noexcept {
  for (std::uint32_t n = 0; n < config_.max_requests_per_cycle; ++n) {
    JobRequest request;
    if (!job_requests_.try_pop(request)) {
      break;
    }
    flags_ |= obs::kFlagRequest;
    if (request.kind == JobRequest::Kind::kDiscardUpTo) {
      ended_job_ = std::max(ended_job_, request.job_id);
      if (streaming_ && active_job_ <= request.job_id) {
        // Planning -> Idle, Moving -> Stopping: on_enter ends the job as kAborted.
        fire(Event::kStopRequested, request.job_id);
      }
      continue;
    }
    // kStart: only a fresh job, only from Idle, only with a stream.
    bool accepted = false;
    if (stream_ != nullptr && !streaming_ && request.job_id > ended_job_ &&
        machine_.state() == State::kIdle) {
      streaming_ = true;
      active_job_ = request.job_id;
      motion_ = 0;
      in_motion_ = false;
      job_end_ = false;
      job_failed_ = false;
      job_outcome_ = JobEventKind::kAborted;
      accepted = fire(Event::kMoveRequested, request.job_id).accepted();
      if (!accepted) {
        streaming_ = false;
        active_job_ = 0;
      }
    }
    if (!accepted) {
      metrics_->jobs[idx(JobEventKind::kRejected)]->inc();
      emit(JobEventKind::kRejected, request.job_id);
      ended_job_ = std::max(ended_job_, request.job_id);
    }
  }
}

void ControlCycle::discard_ended_chunks() noexcept {
  // Invariant: while streaming_, active_job_ > ended_job_, so the playing chunk is never dropped.
  for (std::uint32_t n = 0; n < config_.max_discards_per_cycle; ++n) {
    const motion::TrajectoryChunk* front = stream_->front();
    if (front == nullptr || front->job_id > ended_job_) {
      return;
    }
    stream_->release_front();
    metrics_->chunks_discarded->inc();
  }
}

void ControlCycle::advance_stream() noexcept {
  if (chunk_ == nullptr && !job_end_) {
    const motion::TrajectoryChunk* front = stream_->front();
    if (front != nullptr && front->job_id == active_job_) {
      if ((front->flags & motion::kChunkJobEnd) != 0 || front->count == 0) {
        if ((front->flags & motion::kChunkJobEnd) != 0) {
          job_end_ = true;
          job_failed_ = (front->flags & motion::kChunkJobFailed) != 0;
        }
        stream_->release_front();
      } else {
        chunk_ = front;
        sample_ = 0;
        if ((front->flags & motion::kChunkMotionStart) != 0) {
          motion_ = front->motion;
          in_motion_ = true;
          emit(JobEventKind::kMotionStarted, active_job_);
        }
        if (front->tool != tool_) {
          tool_ = front->tool;
          emit(tool_ != 0 ? JobEventKind::kToolOn : JobEventKind::kToolOff, active_job_);
        }
        if (!(front->payload == payload_)) {
          payload_ = front->payload;
          if (tracker_ != nullptr) {
            tracker_->set_payload(payload_);
          }
        }
      }
    }
  }

  if (chunk_ != nullptr) {
    const motion::StreamSample& s = chunk_->samples[sample_];
    setpoint_.q = s.q;
    setpoint_.qd = s.qd;
    setpoint_.qdd = s.qdd;
    metrics_->samples_played->inc();
    const std::uint32_t count =
        std::min<std::uint32_t>(chunk_->count, static_cast<std::uint32_t>(motion::kChunkSamples));
    if (++sample_ >= count) {
      const bool motion_end = (chunk_->flags & motion::kChunkMotionEnd) != 0;
      stream_->release_front();
      chunk_ = nullptr;
      if (motion_end) {
        in_motion_ = false;
        hold_q_ = setpoint_.q;  // the motion ends at rest: hold its last sample
        emit(JobEventKind::kMotionEnded, active_job_);
      }
    }
    return;
  }

  // Nothing to play: hold the last resting sample.
  setpoint_.q = hold_q_;
  setpoint_.qd = JointVector{};
  setpoint_.qdd = JointVector{};
  if (job_end_) {
    return;  // settling before MotionDone
  }
  if (in_motion_) {
    detect_fault(FaultCode::kTrajectoryUnderrun);  // the arm is moving and the reference is gone
    return;
  }
  metrics_->starved_cycles->inc();
}

void ControlCycle::progress() noexcept {
  switch (machine_.state()) {
    case State::kPlanning: {
      if (streaming_) {
        const motion::TrajectoryChunk* front = stream_->front();
        if (front == nullptr || front->job_id != active_job_) {
          break;  // the planner is still working on the first motion
        }
        if ((front->flags & motion::kChunkJobEnd) != 0) {
          // The job ended before its first motion: nothing to do, or the planner gave up.
          job_outcome_ = (front->flags & motion::kChunkJobFailed) != 0 ? JobEventKind::kFailed
                                                                       : JobEventKind::kDone;
          stream_->release_front();
          fire(Event::kPlanFailed, active_job_);
          break;
        }
        fire(Event::kPlanReady, active_job_);
        break;
      }
      const motion::JogCheck check =
          motion::check_jog(pending_jog_, config_.velocity_limit, config_.max_jog_cruise_s);
      fire(check == motion::JogCheck::kOk ? Event::kPlanReady : Event::kPlanFailed);
      break;
    }
    case State::kMoving:
      if (streaming_) {
        if (job_end_ && chunk_ == nullptr && standstill()) {
          job_outcome_ = job_failed_ ? JobEventKind::kFailed : JobEventKind::kDone;
          if (!fire(Event::kMotionDone, active_job_).accepted()) {
            job_outcome_ = JobEventKind::kAborted;
          }
        }
      } else if (jog_.finished(seconds_since(motion_start_ns_)) && standstill()) {
        fire(Event::kMotionDone);
      }
      break;
    case State::kStopping:
      if (stop_.finished(seconds_since(stop_start_ns_)) && standstill()) {
        fire(Event::kStopComplete);
      }
      break;
    case State::kRecovering: {
      const bool healthy =
          last_read_ok_ && last_write_ok_ && standstill() && overrun_.consecutive() == 0;
      healthy_cycles_ = healthy ? healthy_cycles_ + 1U : 0U;
      if (healthy_cycles_ >= config_.recovery_cycles) {
        fire(Event::kRecoveryDone);
      }
      break;
    }
    case State::kIdle:
    case State::kFault:
    case State::kEStop:
      break;
  }
}

void ControlCycle::compute_command() noexcept {
  if (streaming_ && machine_.state() == State::kMoving) {
    advance_stream();  // may raise kTrajectoryUnderrun (-> Fault, brake below)
  }
  const State state = machine_.state();
  command_.seq = info_.cycle;
  command_.tool = tool_;  // suction is kept in every state, the brake included
  if (safety::is_braking_state(state)) {
    safety::make_brake_command(config_.brake_tau_limit, command_);
    setpoint_.q = measured_.q;
    setpoint_.qd = JointVector{};
    setpoint_.qdd = JointVector{};
    tracking_error_ = 0.0;
    return;
  }
  if (state == State::kMoving) {
    if (!streaming_) {
      jog_.sample(seconds_since(motion_start_ns_), setpoint_);
    }
  } else if (state == State::kStopping) {
    stop_.sample(seconds_since(stop_start_ns_), setpoint_);
  } else {  // Idle, Planning, Recovering: hold position
    setpoint_.q = hold_q_;
    setpoint_.qd = JointVector{};
    setpoint_.qdd = JointVector{};
  }
  command_.tau_limit = config_.tau_limit;
  double worst = 0.0;
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    worst = std::max(worst, std::abs(setpoint_.q[i] - measured_.q[i]));
  }
  tracking_error_ = worst;
  if (tracker_ != nullptr && (state == State::kMoving || state == State::kStopping)) {
    command_.mode = driver::CommandMode::kTorque;
    command_.qd = JointVector{};
    tracker_->compute(setpoint_, measured_, command_.tau);
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      const double limit = config_.tau_limit[i];
      const double tau = command_.tau[i];
      command_.tau[i] = std::isfinite(tau) ? std::clamp(tau, -limit, limit) : 0.0;
    }
    return;
  }
  command_.mode = driver::CommandMode::kVelocity;
  command_.tau = JointVector{};
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const double error = setpoint_.q[i] - measured_.q[i];
    const double qd = setpoint_.qd[i] + config_.accel_feedforward_s * setpoint_.qdd[i] +
                      config_.position_gain * error;
    const double limit = config_.velocity_limit[i];
    command_.qd[i] = std::isfinite(qd) ? std::clamp(qd, -limit, limit) : 0.0;
  }
}

void ControlCycle::track_stop() noexcept {
  if (!stop_active_ || !standstill()) {
    return;
  }
  // A controlled stop is complete when its profile has ended (StopComplete fired) and the arm is
  // at rest; a brake stop when the arm is at rest.
  if (active_stop_.kind == StopKind::kControlled && machine_.state() == State::kStopping) {
    return;
  }
  active_stop_.end_cycle = info_.cycle;
  active_stop_.end_ns = info_.scheduled_ns;
  active_stop_.q_end = measured_.q;
  active_stop_.sequence = ++stop_sequence_;
  last_stop_.store(active_stop_);
  stop_active_ = false;
  flags_ |= obs::kFlagStopDone;
  metrics_->stops[idx(active_stop_.kind)]->inc();
  metrics_->last_stop_duration->set(active_stop_.duration_s());
  metrics_->last_stop_distance->set(active_stop_.max_distance_rad());
}

void ControlCycle::publish() noexcept {
  const State state = machine_.state();
  state_pub_.store(state, std::memory_order_relaxed);
  if (state != published_state_) {
    metrics_->state[idx(published_state_)]->set(0.0);
    metrics_->state[idx(state)]->set(1.0);
    metrics_->state_code->set(static_cast<double>(idx(state)));
    published_state_ = state;
  }
  metrics_->consecutive_overruns->set(static_cast<double>(overrun_.consecutive()));
  metrics_->tracking_error->set(tracking_error_);

  const std::int64_t heartbeat_age = watchdog_.age_ns(info_.wake_ns);
  ControlSnapshot snap;
  snap.cycle = info_.cycle;
  snap.stamp_ns = info_.scheduled_ns;
  snap.heartbeat_age_ns = heartbeat_age;
  snap.state = state;
  snap.fault = latched_fault_;
  snap.mode = command_.mode;
  snap.stop_in_progress = stop_active_;
  snap.consecutive_overruns = overrun_.consecutive();
  snap.q = measured_.q;
  snap.qd = measured_.qd;
  snap.tau = measured_.tau;
  snap.q_ref = setpoint_.q;
  snap.qd_ref = setpoint_.qd;
  snap.cmd = command_.mode == driver::CommandMode::kTorque ? command_.tau : command_.qd;
  snap.job_id = active_job_;
  snap.motion = motion_;
  snap.tool = tool_;
  snapshot_.store(snap);

  if (logger_ != nullptr) {
    obs::LogRecord rec;
    rec.cycle = info_.cycle;
    rec.scheduled_ns = info_.scheduled_ns;
    rec.wake_ns = info_.wake_ns;
    rec.heartbeat_age_ns = heartbeat_age;
    rec.q = snap.q;
    rec.qd = snap.qd;
    rec.tau = snap.tau;
    rec.q_ref = snap.q_ref;
    rec.qd_ref = snap.qd_ref;
    rec.cmd = snap.cmd;
    rec.state = static_cast<std::uint8_t>(state);
    rec.mode = static_cast<std::uint8_t>(command_.mode);
    rec.fault = static_cast<std::uint8_t>(latched_fault_);
    rec.event = last_event_;
    rec.flags = flags_;
    rec.end_ns = rt::now_ns();
    logger_->try_log(rec);
  }
}

rt::CycleResult ControlCycle::step(const rt::CycleInfo& info) noexcept {
  info_ = info;
  flags_ = 0;
  last_event_ = kNoEvent;

  // 1. Measure.
  const driver::DriverResult read = driver_.read(measured_);
  if (read == driver::DriverResult::kOk) {
    last_read_ok_ = true;
    read_errors_in_row_ = 0;
    if (!hold_valid_) {
      hold_q_ = measured_.q;  // first sample: hold where the arm is
      hold_valid_ = true;
    }
  } else {
    last_read_ok_ = false;
    flags_ |= obs::kFlagReadError;
    metrics_->read_errors->inc();
    if (++read_errors_in_row_ == config_.read_error_limit) {
      detect_fault(read == driver::DriverResult::kNotConnected ? FaultCode::kPlantLost
                                                               : FaultCode::kDriverRead);
    }
  }

  // 2. Timing: a storm of consecutive overruns means we can no longer trust our own period.
  if (info.previous_overran) {
    flags_ |= obs::kFlagPrevOverrun;
  }
  if (overrun_.update(info.previous_overran)) {
    detect_fault(FaultCode::kOverrunStorm);
  }

  // 3. Emergency stop (any thread, outside the queues), client requests and the planner's job
  //    requests (each bounded per cycle), then drop chunks of ended jobs (bounded).
  const std::uint64_t estops = estop_requests_.load(std::memory_order_acquire);
  if (estops != estop_seen_) {
    estop_seen_ = estops;
    flags_ |= obs::kFlagRequest;
    metrics_->requests[idx(RequestKind::kEStop)]->inc();
    fire(Event::kEStopPressed);
  }
  for (std::uint32_t n = 0; n < config_.max_requests_per_cycle; ++n) {
    ControlRequest request;
    if (!requests_.try_pop(request)) {
      break;
    }
    handle_request(request);
  }
  if (stream_ != nullptr) {
    handle_job_requests();
    discard_ended_chunks();
  }

  // 4. Heartbeat (armed only while Planning/Moving).
  if (watchdog_.expired(info.wake_ns)) {
    flags_ |= obs::kFlagHeartbeatExpired;
    metrics_->heartbeat_losses->inc();
    fire(Event::kHeartbeatLost);
  }

  // 5. Progress of the current state.
  progress();

  // 6. Output.
  compute_command();
  if (driver_.write(command_) == driver::DriverResult::kOk) {
    last_write_ok_ = true;
    write_errors_in_row_ = 0;
  } else {
    last_write_ok_ = false;
    flags_ |= obs::kFlagWriteError;
    metrics_->write_errors->inc();
    if (++write_errors_in_row_ == config_.write_error_limit) {
      detect_fault(FaultCode::kDriverWrite);
    }
  }

  // 7. Stop measurement, 8. publish.
  track_stop();
  publish();
  return rt::CycleResult::kContinue;
}

}  // namespace rcs::control
