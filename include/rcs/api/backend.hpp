// The two interfaces the API layer depends on. The API server (M4) is written and tested against
// fakes of these; the job pipeline (M5) and the safety layer (M6) implement them for real.
//
// Threading contract: every method is called from the single API thread only, so an
// implementation needs no locking for API-side state. Every method MUST return quickly and MUST
// NOT block (no waiting on a full queue, no waiting for the motion to finish): the API thread
// serves all clients and the state stream, so one blocking call stalls everybody. When a bounded
// queue is full, return SubmitResult::busy() and the client gets BUSY immediately.
#pragma once

#include <cstdint>
#include <string>
#include <utility>

#include "rcs/api/protocol.hpp"

namespace rcs::api {

struct SubmitResult {
  enum class Kind : std::uint8_t {
    kAccepted,  // queued or executed -> reply OK
    kBusy,      // bounded queue full, nothing done -> reply BUSY (not cached, may be retried)
    kInvalid,   // refused in the current state, reason says why -> reply REJECTED
  };
  Kind kind = Kind::kAccepted;
  std::uint64_t job_id = 0;  // motion commands: id of the queued job (0 if not applicable)
  std::string reason;        // kInvalid only: human-readable reason sent to the client

  static SubmitResult accepted(std::uint64_t job_id = 0) { return {Kind::kAccepted, job_id, {}}; }
  static SubmitResult busy() { return {Kind::kBusy, 0, {}}; }
  static SubmitResult invalid(std::string why) { return {Kind::kInvalid, 0, std::move(why)}; }
};

class CommandSink {
 public:
  virtual ~CommandSink() = default;

  // Queue a motion command (MoveJ, MoveL, PickPlace, RunJob). Arguments are already validated
  // against ValidationLimits (finite, inside joint limits, ...). Must not block.
  virtual SubmitResult submit(const MotionCommand& cmd) = 0;
  // Controlled stop: decelerate along the current path, drop queued motions.
  virtual SubmitResult stop() = 0;
  // Emergency stop. Must always be accepted (never busy): it bypasses every queue.
  virtual SubmitResult estop() = 0;
  // Clear a fault or EStop latch.
  virtual SubmitResult reset() = 0;
  // Payload attached to the flange (validated: finite, 0 <= mass <= max, |com| <= max).
  virtual SubmitResult set_payload(const SetPayload& payload) = 0;
  // A client is alive (every Ping, M5): feeds the motion watchdog. Must not block.
  virtual void heartbeat() {}
};

class StateSource {
 public:
  virtual ~StateSource() = default;

  // Latest robot state. Called on every GetState and at the publish rate (default 250 Hz).
  // Must be bounded-time and non-blocking, e.g. a seqlock read of the RT thread's snapshot.
  virtual RobotStateSnapshot snapshot() const = 0;
};

}  // namespace rcs::api
