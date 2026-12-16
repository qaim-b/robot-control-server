// The state machine is checked against an expected matrix written out by hand below, cell by
// cell, independently of kTransitionRules: every one of the 7 x 11 (state, event) pairs is fired
// and must either move to the expected state or be rejected with the state unchanged. Every guard
// of every guarded transition is then failed on purpose.
#include "rcs/safety/state_machine.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <string>

#include "rcs/rt/alloc_guard.hpp"

namespace {

using rcs::safety::Event;
using rcs::safety::GuardInputs;
using rcs::safety::Outcome;
using rcs::safety::State;
using rcs::safety::StateMachine;

constexpr std::size_t kS = rcs::safety::kStateCount;
constexpr std::size_t kE = rcs::safety::kEventCount;

constexpr std::array<State, kS> kAllStates{State::kIdle,      State::kPlanning, State::kMoving,
                                           State::kStopping,  State::kFault,    State::kEStop,
                                           State::kRecovering};
constexpr std::array<Event, kE> kAllEvents{
    Event::kMoveRequested, Event::kPlanReady,     Event::kPlanFailed,   Event::kMotionDone,
    Event::kStopRequested, Event::kHeartbeatLost, Event::kStopComplete, Event::kFaultDetected,
    Event::kEStopPressed,  Event::kReset,         Event::kRecoveryDone};

// Expected matrix. '-' = rejected. Letters: I Idle, P Planning, M Moving, S Stopping, F Fault,
// E EStop, R Recovering. Columns in kAllEvents order:
//   Move PlanRdy PlanFail MotDone StopReq HbLost StopCmpl Fault EStop Reset RecDone
constexpr std::array<const char*, kS> kExpected{
    /* Idle       */ "P------FE--",
    /* Planning   */ "-MI-II-FE--",
    /* Moving     */ "---ISS-FE--",
    /* Stopping   */ "------IFE--",
    /* Fault      */ "--------ER-",
    /* EStop      */ "---------R-",
    /* Recovering */ "-------FE-I",
};

// Every row must be exactly kE characters long; the first test checks it, so a typo in this
// table cannot silently pass.

State decode(char c) {
  switch (c) {
    case 'I':
      return State::kIdle;
    case 'P':
      return State::kPlanning;
    case 'M':
      return State::kMoving;
    case 'S':
      return State::kStopping;
    case 'F':
      return State::kFault;
    case 'E':
      return State::kEStop;
    case 'R':
      return State::kRecovering;
    default:
      ADD_FAILURE() << "bad cell '" << c << "'";
      return State::kIdle;
  }
}

constexpr GuardInputs kAllGuardsTrue{true, true};

TEST(StateMachine, ExpectedMatrixIsWellFormed) {
  for (std::size_t s = 0; s < kS; ++s) {
    EXPECT_EQ(std::string(kExpected[s]).size(), kE)
        << "row " << rcs::safety::to_string(kAllStates[s]);
  }
}

TEST(StateMachine, EveryStateEventPairMatchesTheExpectedMatrix) {
  int allowed = 0;
  int rejected = 0;
  for (std::size_t s = 0; s < kS; ++s) {
    const std::string row = kExpected[s];
    ASSERT_EQ(row.size(), kE);
    for (std::size_t e = 0; e < kE; ++e) {
      StateMachine machine(kAllStates[s]);
      const auto result = machine.fire(kAllEvents[e], kAllGuardsTrue);
      const std::string where = std::string(rcs::safety::to_string(kAllStates[s])) + " + " +
                                rcs::safety::to_string(kAllEvents[e]);
      EXPECT_EQ(result.from, kAllStates[s]) << where;
      if (row[e] == '-') {
        ++rejected;
        EXPECT_EQ(result.outcome, Outcome::kNotAllowed) << where;
        EXPECT_FALSE(result.accepted()) << where;
        EXPECT_EQ(result.to, kAllStates[s]) << where;
        EXPECT_EQ(machine.state(), kAllStates[s]) << where << ": rejected event changed state";
      } else {
        ++allowed;
        const State target = decode(row[e]);
        EXPECT_EQ(result.outcome, Outcome::kAccepted) << where;
        EXPECT_EQ(result.to, target) << where;
        EXPECT_EQ(machine.state(), target) << where;
      }
    }
  }
  EXPECT_EQ(allowed, static_cast<int>(rcs::safety::kTransitionRules.size()));
  EXPECT_EQ(allowed + rejected, static_cast<int>(kS * kE));
}

TEST(StateMachine, TableAndRuleListAgree) {
  // Every rule is reachable through the dense table, and the table has nothing else.
  int cells = 0;
  for (std::size_t s = 0; s < kS; ++s) {
    for (std::size_t e = 0; e < kE; ++e) {
      cells += StateMachine::rule(kAllStates[s], kAllEvents[e]).allowed ? 1 : 0;
    }
  }
  EXPECT_EQ(cells, static_cast<int>(rcs::safety::kTransitionRules.size()));
  for (const auto& rule : rcs::safety::kTransitionRules) {
    const auto& cell = StateMachine::rule(rule.from, rule.event);
    EXPECT_TRUE(cell.allowed);
    EXPECT_EQ(cell.to, rule.to);
    EXPECT_EQ(cell.guards, rule.guards);
  }
}

TEST(StateMachine, EveryGuardOfEveryGuardedTransitionIsEnforced) {
  int guarded = 0;
  for (const auto& rule : rcs::safety::kTransitionRules) {
    for (const std::uint8_t guard : {rcs::safety::kGuardDriverOk, rcs::safety::kGuardStandstill}) {
      if ((rule.guards & guard) == 0) {
        continue;
      }
      ++guarded;
      const GuardInputs inputs{guard != rcs::safety::kGuardDriverOk,
                               guard != rcs::safety::kGuardStandstill};
      StateMachine machine(rule.from);
      const auto result = machine.fire(rule.event, inputs);
      const std::string where = std::string(rcs::safety::to_string(rule.from)) + " + " +
                                rcs::safety::to_string(rule.event);
      EXPECT_EQ(result.outcome, Outcome::kGuardFailed) << where;
      EXPECT_EQ(result.failed_guards, guard) << where;
      EXPECT_EQ(machine.state(), rule.from) << where;
    }
  }
  // Idle+Move, Planning+PlanReady (driver ok); Moving+MotionDone, Stopping+StopComplete
  // (standstill); Fault+Reset, EStop+Reset, Recovering+RecoveryDone (both).
  EXPECT_EQ(guarded, 10);
}

TEST(StateMachine, UnguardedTransitionsIgnoreGuardInputs) {
  // EStop must work even when the driver is failing and the arm is moving.
  for (const State s : {State::kIdle, State::kPlanning, State::kMoving, State::kStopping,
                        State::kFault, State::kRecovering}) {
    StateMachine machine(s);
    EXPECT_TRUE(machine.fire(Event::kEStopPressed, GuardInputs{false, false}).accepted())
        << rcs::safety::to_string(s);
    EXPECT_EQ(machine.state(), State::kEStop);
  }
  StateMachine moving(State::kMoving);
  EXPECT_TRUE(moving.fire(Event::kHeartbeatLost, GuardInputs{false, false}).accepted());
  EXPECT_EQ(moving.state(), State::kStopping);
}

TEST(StateMachine, HappyPathAndRecoveryPath) {
  StateMachine m;
  EXPECT_EQ(m.state(), State::kIdle);
  for (const auto& [event, expected] : std::array<std::pair<Event, State>, 9>{{
           {Event::kMoveRequested, State::kPlanning},
           {Event::kPlanReady, State::kMoving},
           {Event::kHeartbeatLost, State::kStopping},
           {Event::kStopComplete, State::kIdle},
           {Event::kMoveRequested, State::kPlanning},
           {Event::kPlanReady, State::kMoving},
           {Event::kFaultDetected, State::kFault},
           {Event::kReset, State::kRecovering},
           {Event::kRecoveryDone, State::kIdle},
       }}) {
    EXPECT_TRUE(m.fire(event, kAllGuardsTrue).accepted()) << rcs::safety::to_string(event);
    EXPECT_EQ(m.state(), expected);
  }
}

TEST(StateMachine, FireDoesNotAllocate) {
  StateMachine m;
  int accepted = 0;
  {
    const rcs::rt::ScopedRtFlag rt;
    for (int round = 0; round < 1000; ++round) {
      for (const Event e : kAllEvents) {
        accepted += m.fire(e, kAllGuardsTrue).accepted() ? 1 : 0;
      }
    }
  }
  EXPECT_GT(accepted, 0);
}

TEST(StateMachine, NamesAreDistinct) {
  for (std::size_t a = 0; a < kS; ++a) {
    for (std::size_t b = a + 1; b < kS; ++b) {
      EXPECT_STRNE(rcs::safety::to_string(kAllStates[a]), rcs::safety::to_string(kAllStates[b]));
    }
  }
  for (std::size_t a = 0; a < kE; ++a) {
    for (std::size_t b = a + 1; b < kE; ++b) {
      EXPECT_STRNE(rcs::safety::to_string(kAllEvents[a]), rcs::safety::to_string(kAllEvents[b]));
    }
  }
}

}  // namespace
