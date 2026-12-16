// Safety state machine of the controller.
//
//   Idle -> Planning -> Moving -> { Stopping -> Idle | Fault | EStop } -> Recovering -> Idle
//
// Table-driven: kTransitionRules below lists every allowed (state, event) pair, its target state
// and its guards. Any pair not in the list is rejected (Outcome::kNotAllowed) and leaves the
// state unchanged. An allowed pair whose guard is false is rejected with Outcome::kGuardFailed.
// tests/safety/state_machine_test.cpp checks all 7 x 11 (state, event) cells against an
// independently written expected matrix, and every guard of every guarded transition.
//
// RT-safe: fire() is noexcept, allocation-free and O(1) (two array lookups). The machine is
// owned by the RT thread; other threads see its state through the control snapshot.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace rcs::safety {

enum class State : std::uint8_t {
  kIdle = 0,    ///< at rest, holding position; accepts motion requests
  kPlanning,    ///< a motion was requested and is being planned (M5: planner thread)
  kMoving,      ///< executing a motion; the client heartbeat is supervised
  kStopping,    ///< controlled stop: synchronised deceleration to zero velocity (stop cat. 2)
  kFault,       ///< the system detected a fault; brake applied, waits for Reset
  kEStop,       ///< emergency stop requested; brake applied, waits for Reset
  kRecovering,  ///< after Reset: re-synchronise, prove the link is healthy, then Idle
};
inline constexpr std::size_t kStateCount = 7;

enum class Event : std::uint8_t {
  kMoveRequested = 0,  ///< client asked for a motion
  kPlanReady,          ///< the motion was planned and validated
  kPlanFailed,         ///< planning or validation failed (the request is refused)
  kMotionDone,         ///< the motion finished
  kStopRequested,      ///< client asked for a (controlled) stop
  kHeartbeatLost,      ///< the commanding client's heartbeat deadline passed
  kStopComplete,       ///< the controlled stop reached zero velocity
  kFaultDetected,      ///< driver error, overrun storm, ... (see control::FaultCode)
  kEStopPressed,       ///< emergency stop
  kReset,              ///< operator reset after Fault or EStop
  kRecoveryDone,       ///< recovery checks passed
};
inline constexpr std::size_t kEventCount = 11;

/// Guard bits. A transition lists the guards that must all hold.
inline constexpr std::uint8_t kGuardNone = 0;
inline constexpr std::uint8_t kGuardDriverOk = 1U << 0;    ///< last driver read and write ok
inline constexpr std::uint8_t kGuardStandstill = 1U << 1;  ///< every joint below standstill speed

/// Facts the guards are evaluated against, gathered by the caller each cycle.
struct GuardInputs {
  bool driver_ok{false};
  bool standstill{false};

  [[nodiscard]] constexpr std::uint8_t mask() const noexcept {
    return static_cast<std::uint8_t>((driver_ok ? kGuardDriverOk : kGuardNone) |
                                     (standstill ? kGuardStandstill : kGuardNone));
  }
};

/// One allowed transition (a row of the table).
struct TransitionRule {
  State from;
  Event event;
  State to;
  std::uint8_t guards;
};

// clang-format off
/// Every allowed transition. Anything else is rejected.
inline constexpr std::array<TransitionRule, 23> kTransitionRules{{
  // from                 event                    to                   guards
  {State::kIdle,       Event::kMoveRequested,  State::kPlanning,   kGuardDriverOk},
  {State::kIdle,       Event::kFaultDetected,  State::kFault,      kGuardNone},
  {State::kIdle,       Event::kEStopPressed,   State::kEStop,      kGuardNone},

  {State::kPlanning,   Event::kPlanReady,      State::kMoving,     kGuardDriverOk},
  {State::kPlanning,   Event::kPlanFailed,     State::kIdle,       kGuardNone},
  {State::kPlanning,   Event::kStopRequested,  State::kIdle,       kGuardNone},
  {State::kPlanning,   Event::kHeartbeatLost,  State::kIdle,       kGuardNone},
  {State::kPlanning,   Event::kFaultDetected,  State::kFault,      kGuardNone},
  {State::kPlanning,   Event::kEStopPressed,   State::kEStop,      kGuardNone},

  {State::kMoving,     Event::kMotionDone,     State::kIdle,       kGuardStandstill},
  {State::kMoving,     Event::kStopRequested,  State::kStopping,   kGuardNone},
  {State::kMoving,     Event::kHeartbeatLost,  State::kStopping,   kGuardNone},
  {State::kMoving,     Event::kFaultDetected,  State::kFault,      kGuardNone},
  {State::kMoving,     Event::kEStopPressed,   State::kEStop,      kGuardNone},

  {State::kStopping,   Event::kStopComplete,   State::kIdle,       kGuardStandstill},
  {State::kStopping,   Event::kFaultDetected,  State::kFault,      kGuardNone},
  {State::kStopping,   Event::kEStopPressed,   State::kEStop,      kGuardNone},

  {State::kFault,      Event::kEStopPressed,   State::kEStop,      kGuardNone},
  {State::kFault,      Event::kReset,          State::kRecovering, kGuardDriverOk | kGuardStandstill},

  {State::kEStop,      Event::kReset,          State::kRecovering, kGuardDriverOk | kGuardStandstill},

  {State::kRecovering, Event::kRecoveryDone,   State::kIdle,       kGuardDriverOk | kGuardStandstill},
  {State::kRecovering, Event::kFaultDetected,  State::kFault,      kGuardNone},
  {State::kRecovering, Event::kEStopPressed,   State::kEStop,      kGuardNone},
}};
// clang-format on

/// A cell of the (state x event) matrix.
struct Cell {
  bool allowed{false};
  State to{State::kIdle};
  std::uint8_t guards{kGuardNone};
};

using TransitionTable = std::array<std::array<Cell, kEventCount>, kStateCount>;

/// Builds the dense matrix from the rule list at compile time.
[[nodiscard]] consteval TransitionTable build_transition_table() {
  TransitionTable table{};
  for (const TransitionRule& rule : kTransitionRules) {
    Cell& cell = table[static_cast<std::size_t>(rule.from)][static_cast<std::size_t>(rule.event)];
    if (cell.allowed && (cell.to != rule.to || cell.guards != rule.guards)) {
      throw "conflicting rules for one (state, event) pair";  // compile-time error
    }
    cell = Cell{true, rule.to, rule.guards};
  }
  return table;
}

inline constexpr TransitionTable kTransitionTable = build_transition_table();

enum class Outcome : std::uint8_t {
  kAccepted = 0,  ///< the transition happened
  kNotAllowed,    ///< no rule for this (state, event): state unchanged
  kGuardFailed,   ///< a rule exists but a guard is false: state unchanged
};

struct FireResult {
  Outcome outcome{Outcome::kNotAllowed};
  State from{State::kIdle};
  State to{State::kIdle};  ///< the state after the call (== from unless accepted)
  std::uint8_t failed_guards{kGuardNone};

  [[nodiscard]] bool accepted() const noexcept { return outcome == Outcome::kAccepted; }
};

class StateMachine {
 public:
  constexpr explicit StateMachine(State initial = State::kIdle) noexcept : state_(initial) {}

  /// Applies `event` in the current state. noexcept, no allocation, O(1).
  constexpr FireResult fire(Event event, GuardInputs inputs) noexcept {
    const Cell& cell = rule(state_, event);
    FireResult result{Outcome::kNotAllowed, state_, state_, kGuardNone};
    if (!cell.allowed) {
      return result;
    }
    const auto missing = static_cast<std::uint8_t>(cell.guards & ~inputs.mask());
    if (missing != 0) {
      result.outcome = Outcome::kGuardFailed;
      result.failed_guards = missing;
      return result;
    }
    state_ = cell.to;
    result.outcome = Outcome::kAccepted;
    result.to = cell.to;
    return result;
  }

  [[nodiscard]] constexpr State state() const noexcept { return state_; }

  [[nodiscard]] static constexpr const Cell& rule(State state, Event event) noexcept {
    return kTransitionTable[static_cast<std::size_t>(state)][static_cast<std::size_t>(event)];
  }

 private:
  State state_;
};

[[nodiscard]] const char* to_string(State state) noexcept;
[[nodiscard]] const char* to_string(Event event) noexcept;
[[nodiscard]] const char* to_string(Outcome outcome) noexcept;

/// The robot may be commanded to move only in these states; elsewhere the output is a hold or a
/// brake.
[[nodiscard]] constexpr bool is_motion_state(State s) noexcept {
  return s == State::kMoving || s == State::kStopping;
}
/// States that apply the brake command.
[[nodiscard]] constexpr bool is_braking_state(State s) noexcept {
  return s == State::kFault || s == State::kEStop;
}

}  // namespace rcs::safety
