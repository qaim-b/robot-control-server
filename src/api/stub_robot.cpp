#include "rcs/api/stub_robot.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace rcs::api {

namespace {

constexpr JointArray kHome = {0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0};

// A made-up joint configuration above box `id` (the stub has no IK and no cell model).
JointArray box_pose(std::uint32_t id) {
  JointArray q = kHome;
  q[0] = -1.0 + 0.18 * static_cast<double>(id % 12);
  q[1] = -1.2 - 0.05 * static_cast<double>(id % 3);
  return q;
}

double seconds(std::chrono::steady_clock::duration d) {
  return std::chrono::duration<double>(d).count();
}

}  // namespace

StubRobot::StubRobot() : StubRobot(Config{}) {}

StubRobot::StubRobot(Config config)
    : config_(config),
      t0_(Clock::now()),
      segment_start_(t0_),
      segment_from_(kHome),
      q_hold_(kHome) {}

void StubRobot::advance(Clock::time_point now) const {
  while (!queue_.empty()) {
    const Segment& seg = queue_.front();
    const auto dur =
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seg.duration_s));
    if (now - segment_start_ < dur) break;
    q_hold_ = seg.target;
    segment_from_ = seg.target;
    segment_start_ += dur;
    queue_.pop_front();
  }
}

JointArray StubRobot::queue_end() const {
  return queue_.empty() ? q_hold_ : queue_.back().target;
}

SubmitResult StubRobot::submit(const MotionCommand& cmd) {
  std::lock_guard lock(mu_);
  const auto now = Clock::now();
  advance(now);
  ++counters_.submits;
  if (estop_latched_) return SubmitResult::invalid("robot is in ESTOP; send Reset first");

  std::vector<Segment> segs;
  const JointArray from = queue_end();
  const double scale_time = config_.instant ? 0.0 : 1.0;
  if (const auto* mj = std::get_if<MoveJ>(&cmd)) {
    Segment s;
    double max_delta = 0.0;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      s.target[i] = mj->q[static_cast<Eigen::Index>(i)];
      max_delta = std::max(max_delta, std::abs(s.target[i] - from[i]));
    }
    s.duration_s = scale_time * max_delta / (config_.joint_speed * mj->speed_scale);
    segs.push_back(s);
  } else if (const auto* ml = std::get_if<MoveL>(&cmd)) {
    segs.push_back({0, from, scale_time * config_.task_seconds / ml->speed_scale});
  } else if (const auto* pp = std::get_if<PickPlace>(&cmd)) {
    segs.push_back({0, box_pose(pp->box_id), scale_time * config_.task_seconds});
  } else if (const auto* rj = std::get_if<RunJob>(&cmd)) {
    for (auto id : rj->box_ids)
      segs.push_back({0, box_pose(id), scale_time * config_.task_seconds});
  }

  // Capacity counts queued jobs (a RunJob is one job with several segments).
  std::size_t jobs = 0;
  std::uint64_t last = 0;
  for (const auto& s : queue_) {
    if (s.job_id != last) ++jobs;
    last = s.job_id;
  }
  if (jobs >= config_.queue_capacity) {
    ++counters_.busy;
    return SubmitResult::busy();
  }

  const std::uint64_t job = next_job_id_++;
  if (queue_.empty()) {
    segment_start_ = now;
    segment_from_ = q_hold_;
  }
  for (auto& s : segs) {
    s.job_id = job;
    queue_.push_back(s);
  }
  advance(now);
  ++counters_.accepted;
  return SubmitResult::accepted(job);
}

SubmitResult StubRobot::stop() {
  std::lock_guard lock(mu_);
  const auto now = Clock::now();
  advance(now);
  if (!queue_.empty()) {
    // Hold wherever the interpolation is right now.
    const Segment& seg = queue_.front();
    const double a = seg.duration_s > 0
                         ? std::clamp(seconds(now - segment_start_) / seg.duration_s, 0.0, 1.0)
                         : 1.0;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      q_hold_[i] = segment_from_[i] + a * (seg.target[i] - segment_from_[i]);
    }
    queue_.clear();
  }
  ++counters_.stops;
  return SubmitResult::accepted();
}

SubmitResult StubRobot::estop() {
  stop();
  std::lock_guard lock(mu_);
  --counters_.stops;
  ++counters_.estops;
  estop_latched_ = true;
  return SubmitResult::accepted();
}

SubmitResult StubRobot::reset() {
  std::lock_guard lock(mu_);
  ++counters_.resets;
  estop_latched_ = false;
  return SubmitResult::accepted();
}

SubmitResult StubRobot::set_payload(const SetPayload& payload) {
  std::lock_guard lock(mu_);
  if (estop_latched_) return SubmitResult::invalid("robot is in ESTOP; send Reset first");
  ++counters_.payloads;
  payload_mass_ = payload.mass;
  return SubmitResult::accepted();
}

RobotStateSnapshot StubRobot::snapshot() const {
  std::lock_guard lock(mu_);
  const auto now = Clock::now();
  advance(now);
  RobotStateSnapshot s;
  // A 1 kHz "control cycle" counter, like the RT thread's.
  s.sequence = static_cast<std::uint64_t>(
                   std::chrono::duration_cast<std::chrono::milliseconds>(now - t0_).count()) +
               1;
  s.timestamp_ns = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
  if (queue_.empty()) {
    s.q = q_hold_;
    s.mode = estop_latched_ ? RobotMode::kEStop : RobotMode::kIdle;
  } else {
    const Segment& seg = queue_.front();
    const double a = seg.duration_s > 0
                         ? std::clamp(seconds(now - segment_start_) / seg.duration_s, 0.0, 1.0)
                         : 1.0;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      const double d = seg.target[i] - segment_from_[i];
      s.q[i] = segment_from_[i] + a * d;
      s.qd[i] = seg.duration_s > 0 ? d / seg.duration_s : 0.0;
    }
    s.mode = RobotMode::kMoving;
    s.job_id = seg.job_id;
  }
  s.tau[1] = payload_mass_ * config_.tau_per_kg * std::cos(s.q[1]);
  s.tau[2] = 0.5 * payload_mass_ * config_.tau_per_kg * std::cos(s.q[1] + s.q[2]);
  return s;
}

StubRobot::Counters StubRobot::counters() const {
  std::lock_guard lock(mu_);
  return counters_;
}

std::size_t StubRobot::queue_depth() const {
  std::lock_guard lock(mu_);
  return queue_.size();
}

}  // namespace rcs::api
