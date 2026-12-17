// A job for the planner, and the interface the API backend queues jobs through (M5). Kept apart
// from JobPlanner so the backend (and rcs_server without arm-motion-control) does not depend on
// amc.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "rcs/driver/robot_driver.hpp"

namespace rcs::jobs {

struct JobSpec {
  enum class Kind : std::uint8_t {
    kPickPlace,  ///< put `items` away (scenario indices); the planner chooses the order
    kMoveJ,      ///< joint-space transit to `target`
  };
  Kind kind{Kind::kPickPlace};
  std::uint64_t id{0};  ///< strictly increasing over the server's lifetime
  std::vector<int> items;
  driver::JointVector target{};
  double speed_scale{1.0};      ///< kMoveJ: scales the speed limits (accelerations by its square)
  std::int64_t received_ns{0};  ///< CLOCK_MONOTONIC when the API accepted the command
};

class JobQueue {
 public:
  virtual ~JobQueue() = default;
  /// Queues a job. Never blocks. False if the queue is full.
  virtual bool enqueue(JobSpec job) = 0;
  /// Drops the queued jobs and cancels the running one. Never blocks.
  virtual void cancel_all() = 0;
  /// Jobs waiting behind the running one.
  [[nodiscard]] virtual std::size_t queued() const = 0;
  /// Items of the kitchen the jobs work on.
  [[nodiscard]] virtual int num_items() const noexcept = 0;

 protected:
  JobQueue() = default;
  JobQueue(const JobQueue&) = default;
  JobQueue& operator=(const JobQueue&) = default;
  JobQueue(JobQueue&&) = default;
  JobQueue& operator=(JobQueue&&) = default;
};

}  // namespace rcs::jobs
