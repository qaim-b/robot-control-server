#include "rcs/jobs/server_backend.hpp"

#include <algorithm>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

#include "rcs/rt/clock.hpp"

namespace rcs::jobs {

using api::SubmitResult;
using safety::State;

ServerBackend::ServerBackend(control::ControlCycle& cycle, JobQueue* jobs, SceneReader scene)
    : cycle_(cycle), jobs_(jobs), scene_(std::move(scene)) {}

SubmitResult ServerBackend::submit(const api::MotionCommand& cmd) {
  if (std::holds_alternative<api::MoveL>(cmd)) {
    return SubmitResult::invalid(
        "MoveL is not supported: the job pipeline plans MoveJ, PickPlace and RunJob");
  }
  if (jobs_ == nullptr) {
    return SubmitResult::invalid(
        "no job planner in this server (it needs arm-motion-control and --driver shm)");
  }
  const State state = cycle_.state();
  switch (state) {
    case State::kFault:
    case State::kEStop:
      return SubmitResult::invalid(std::string("the robot is in ") + safety::to_string(state) +
                                   ": Reset first");
    case State::kStopping:
    case State::kRecovering:
      return SubmitResult::invalid(std::string("the robot is ") + safety::to_string(state) +
                                   "; try again when it is Idle");
    case State::kIdle:
    case State::kPlanning:
    case State::kMoving:
      break;
  }

  JobSpec job;
  job.id = next_job_id_;
  job.received_ns = rt::now_ns();
  std::visit(
      [&job](const auto& c) {
        using T = std::decay_t<decltype(c)>;
        if constexpr (std::is_same_v<T, api::MoveJ>) {
          job.kind = JobSpec::Kind::kMoveJ;
          for (std::size_t i = 0; i < driver::kNumJoints; ++i) {
            job.target[i] = c.q[static_cast<Eigen::Index>(i)];
          }
          job.speed_scale = c.speed_scale;
        } else if constexpr (std::is_same_v<T, api::PickPlace>) {
          job.items = {static_cast<int>(c.box_id)};
        } else if constexpr (std::is_same_v<T, api::RunJob>) {
          for (const auto id : c.box_ids) {
            job.items.push_back(static_cast<int>(id));
          }
        }
      },
      cmd);
  for (const int item : job.items) {
    if (item < 0 || item >= jobs_->num_items()) {
      return SubmitResult::invalid("item " + std::to_string(item) + " is not in the kitchen (" +
                                   std::to_string(jobs_->num_items()) + " items)");
    }
  }
  if (!jobs_->enqueue(std::move(job))) {
    return SubmitResult::busy();
  }
  return SubmitResult::accepted(next_job_id_++);
}

SubmitResult ServerBackend::control_request(control::RequestKind kind) {
  control::ControlRequest request;
  request.kind = kind;
  request.id = next_request_id_++;
  return cycle_.submit(request) ? SubmitResult::accepted() : SubmitResult::busy();
}

SubmitResult ServerBackend::stop() {
  if (jobs_ != nullptr) {
    jobs_->cancel_all();
  }
  return control_request(control::RequestKind::kStop);
}

SubmitResult ServerBackend::estop() {
  cycle_.request_estop();  // first: nothing may delay the brake
  if (jobs_ != nullptr) {
    jobs_->cancel_all();
  }
  return SubmitResult::accepted();
}

SubmitResult ServerBackend::reset() {
  return control_request(control::RequestKind::kReset);
}

SubmitResult ServerBackend::set_payload(const api::SetPayload& payload) {
  payload_ = payload;
  return SubmitResult::accepted();
}

void ServerBackend::heartbeat() {
  cycle_.heartbeat();
}

api::RobotStateSnapshot ServerBackend::snapshot() const {
  const control::ControlSnapshot c = cycle_.snapshot();
  api::RobotStateSnapshot s;
  s.sequence = c.cycle;
  s.timestamp_ns = static_cast<std::uint64_t>(c.stamp_ns);
  s.mode = static_cast<api::RobotMode>(static_cast<std::uint8_t>(c.state));
  s.fault_code = static_cast<std::uint32_t>(c.fault);
  s.job_id = c.job_id;
  for (std::size_t i = 0; i < driver::kNumJoints; ++i) {
    s.q[i] = c.q[i];
    s.qd[i] = c.qd[i];
    s.tau[i] = c.tau[i];
  }
  fieldbus::SceneMsg scene{};
  if (scene_ && scene_(scene)) {
    s.num_items =
        std::min<std::uint32_t>(scene.num_items, static_cast<std::uint32_t>(api::kMaxStateItems));
    s.held_item = scene.held_item;
    for (std::size_t i = 0; i < s.num_items; ++i) {
      s.items[i] = scene.poses[i];
    }
  }
  return s;
}

}  // namespace rcs::jobs
