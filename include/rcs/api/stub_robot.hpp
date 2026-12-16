// A stand-in backend for the API until the job pipeline (M5) and safety layer (M6) exist.
// Used by rcs_api_demo, the Python client test and the load benchmark. NOT a robot model:
// motions are straight-line joint interpolations computed lazily from the wall clock.
//
//  - Motion commands go into a bounded queue (`queue_capacity`); when it is full, submit()
//    returns busy(). Each accepted command gets a new job id (1, 2, 3, ...).
//  - MoveJ interpolates to the target at `joint_speed * speed_scale`. MoveL / PickPlace / RunJob
//    have no IK here: they run for a fixed time and move to a pose derived from the box id.
//  - Stop clears the queue and holds position. EStop latches: motion and SetPayload are
//    rejected until Reset.
//  - `instant` makes every motion finish immediately (the queue never fills): the load
//    benchmark uses it to measure the API, not the fake robot.
//  - Every snapshot() is a new sample, so `sequence` counts them: 1, 2, 3, ... It is a counter,
//    not a function of the clock, so it strictly increases however close together two calls
//    are. (An RT-backed source counts control cycles instead and can return the same sequence
//    twice within one cycle; ApiServer does not publish a repeat, see StatePublisher.)
//
// Thread-safe (one mutex): the API thread calls it, tests may inspect it from another thread.
#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>

#include "rcs/api/backend.hpp"

namespace rcs::api {

class StubRobot final : public CommandSink, public StateSource {
 public:
  struct Config {
    std::size_t queue_capacity = 8;
    double joint_speed = 1.0;   // rad/s at speed_scale 1
    double task_seconds = 1.0;  // duration of MoveL / one box of PickPlace or RunJob at scale 1
    bool instant = false;
    double tau_per_kg = 9.81 * 0.4;  // fake gravity torque on the shoulder per kg of payload
  };

  StubRobot();
  explicit StubRobot(Config config);

  SubmitResult submit(const MotionCommand& cmd) override;
  SubmitResult stop() override;
  SubmitResult estop() override;
  SubmitResult reset() override;
  SubmitResult set_payload(const SetPayload& payload) override;
  RobotStateSnapshot snapshot() const override;

  struct Counters {
    std::uint64_t submits = 0;
    std::uint64_t accepted = 0;
    std::uint64_t busy = 0;
    std::uint64_t stops = 0;
    std::uint64_t estops = 0;
    std::uint64_t resets = 0;
    std::uint64_t payloads = 0;
  };
  Counters counters() const;
  std::size_t queue_depth() const;

 private:
  using Clock = std::chrono::steady_clock;
  struct Segment {
    std::uint64_t job_id = 0;
    JointArray target{};
    double duration_s = 0.0;
  };

  void advance(Clock::time_point now) const;  // retire finished segments (mutex held)
  JointArray queue_end() const;               // where the robot is after the queued motions

  Config config_;
  Clock::time_point t0_;
  mutable std::mutex mu_;
  mutable std::deque<Segment> queue_;  // front = executing
  mutable Clock::time_point segment_start_;
  mutable JointArray segment_from_{};   // q at the start of the front segment
  mutable JointArray q_hold_{};         // q when idle
  mutable std::uint64_t sequence_ = 0;  // samples taken by snapshot()
  bool estop_latched_ = false;
  double payload_mass_ = 0.0;
  std::uint64_t next_job_id_ = 1;
  Counters counters_;
};

}  // namespace rcs::api
