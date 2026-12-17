// ServerBackend: the real CommandSink and StateSource behind rcs_server's ZeroMQ API (M5).
//
//   MoveJ, PickPlace, RunJob  -> a JobSpec in the planner's queue (BUSY when it is full); refused
//                                (REJECTED) in Fault, EStop, Stopping and Recovering, and
//                                without a planner
//   MoveL                     -> REJECTED: the job pipeline plans joint-space and pick-and-place
//                                jobs only
//   Stop                      -> drop the queued jobs, cancel the running one, and a Stop
//                                request to the RT thread (controlled stop)
//   EStop                     -> the same, but ControlCycle::request_estop(): never queued, never
//                                BUSY
//   Reset                     -> a Reset request to the RT thread
//   SetPayload                -> accepted and kept, not used: the planner sets the payload of
//                                every item it carries itself (see docs/protocol.md)
//   Ping                      -> ControlCycle::heartbeat()
//   snapshot()                -> the RT thread's ControlSnapshot (seqlock) and, with a scene
//                                reader, the plant's item poses
//
// Called from the API thread only (backend.hpp). The API thread is then the only producer of the
// ControlCycle's request ring: rcs_server never runs its --demo client together with the API.
#pragma once

#include <cstdint>
#include <functional>

#include "rcs/api/backend.hpp"
#include "rcs/control/control_cycle.hpp"
#include "rcs/fieldbus/process_image.hpp"
#include "rcs/jobs/job_queue.hpp"

namespace rcs::jobs {

class ServerBackend final : public api::CommandSink, public api::StateSource {
 public:
  using SceneReader = std::function<bool(fieldbus::SceneMsg&)>;

  /// `jobs` may be null (no planner: motion commands are refused). Both references must outlive
  /// this object.
  ServerBackend(control::ControlCycle& cycle, JobQueue* jobs, SceneReader scene = {});

  api::SubmitResult submit(const api::MotionCommand& cmd) override;
  api::SubmitResult stop() override;
  api::SubmitResult estop() override;
  api::SubmitResult reset() override;
  api::SubmitResult set_payload(const api::SetPayload& payload) override;
  void heartbeat() override;
  [[nodiscard]] api::RobotStateSnapshot snapshot() const override;

  /// The last job id handed out (0 = none).
  [[nodiscard]] std::uint64_t last_job_id() const noexcept { return next_job_id_ - 1; }

 private:
  api::SubmitResult control_request(control::RequestKind kind);

  control::ControlCycle& cycle_;
  JobQueue* jobs_;
  SceneReader scene_;
  std::uint64_t next_job_id_{1};
  std::uint64_t next_request_id_{1};
  api::SetPayload payload_{};
};

}  // namespace rcs::jobs
