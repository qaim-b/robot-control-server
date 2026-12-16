#include "rcs/safety/state_machine.hpp"

namespace rcs::safety {

const char* to_string(State state) noexcept {
  switch (state) {
    case State::kIdle:
      return "Idle";
    case State::kPlanning:
      return "Planning";
    case State::kMoving:
      return "Moving";
    case State::kStopping:
      return "Stopping";
    case State::kFault:
      return "Fault";
    case State::kEStop:
      return "EStop";
    case State::kRecovering:
      return "Recovering";
  }
  return "Unknown";
}

const char* to_string(Event event) noexcept {
  switch (event) {
    case Event::kMoveRequested:
      return "MoveRequested";
    case Event::kPlanReady:
      return "PlanReady";
    case Event::kPlanFailed:
      return "PlanFailed";
    case Event::kMotionDone:
      return "MotionDone";
    case Event::kStopRequested:
      return "StopRequested";
    case Event::kHeartbeatLost:
      return "HeartbeatLost";
    case Event::kStopComplete:
      return "StopComplete";
    case Event::kFaultDetected:
      return "FaultDetected";
    case Event::kEStopPressed:
      return "EStopPressed";
    case Event::kReset:
      return "Reset";
    case Event::kRecoveryDone:
      return "RecoveryDone";
  }
  return "Unknown";
}

const char* to_string(Outcome outcome) noexcept {
  switch (outcome) {
    case Outcome::kAccepted:
      return "accepted";
    case Outcome::kNotAllowed:
      return "not_allowed";
    case Outcome::kGuardFailed:
      return "guard_failed";
  }
  return "unknown";
}

}  // namespace rcs::safety
