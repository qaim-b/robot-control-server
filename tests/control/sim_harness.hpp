// Drives a ControlCycle + FakeDriver on simulated time: no thread, no sleeping, exact cycle
// counts. Used by the deterministic control tests and by the stop benchmark's prediction check.
#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "rcs/control/control_cycle.hpp"
#include "rcs/driver/fake_driver.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace rcs::testing {

class SimHarness {
 public:
  static constexpr std::int64_t kPeriod = 1'000'000;      // 1 kHz
  static constexpr std::int64_t kT0 = 1'000'000'000'000;  // t = 1000 s, arbitrary
  static constexpr std::int64_t kWakeLatency = 20'000;    // pretend 20 us wake-up latency

  explicit SimHarness(control::ControlConfig config = {}, driver::FakeDriverConfig plant = {},
                      obs::BinaryLogger* logger = nullptr)
      : driver(plant), cycle(config, driver, registry, logger) {}

  [[nodiscard]] std::int64_t now() const { return kT0 + static_cast<std::int64_t>(k) * kPeriod; }

  void step(bool previous_overran = false) {
    cycle.step(rt::CycleInfo{k, now(), now() + kWakeLatency, kPeriod, previous_overran});
    ++k;
  }

  void beat() { cycle.heartbeat_at(now()); }

  /// Steps (beating first if `beat_each`) until `done()` or `max_cycles`. Returns done().
  bool run_until(const std::function<bool()>& done, int max_cycles, bool beat_each = true) {
    for (int i = 0; i < max_cycles && !done(); ++i) {
      if (beat_each) {
        beat();
      }
      step();
    }
    return done();
  }

  bool run_until_state(safety::State s, int max_cycles, bool beat_each = true) {
    return run_until([&] { return cycle.state() == s; }, max_cycles, beat_each);
  }

  std::vector<control::TransitionRecord> drain() {
    std::vector<control::TransitionRecord> out;
    control::TransitionRecord r;
    while (cycle.poll_transition(r)) {
      out.push_back(r);
    }
    return out;
  }

  /// The accepted transitions as a list of states entered.
  std::vector<safety::State> states_entered() {
    std::vector<safety::State> out;
    for (const auto& r : drain()) {
      if (r.outcome == safety::Outcome::kAccepted) {
        out.push_back(r.to);
      }
    }
    return out;
  }

  bool submit_move(const driver::JointVector& velocity, double cruise_s, std::uint64_t id = 1) {
    control::ControlRequest req;
    req.kind = control::RequestKind::kMove;
    req.id = id;
    req.jog.velocity = velocity;
    req.jog.cruise_s = cruise_s;
    return cycle.submit(req);
  }

  bool submit(control::RequestKind kind, std::uint64_t id = 2) {
    control::ControlRequest req;
    req.kind = kind;
    req.id = id;
    return cycle.submit(req);
  }

  obs::MetricsRegistry registry;  // declared first: outlives the cycle's metric callbacks
  driver::FakeDriver driver;
  control::ControlCycle cycle;
  std::uint64_t k{0};
};

}  // namespace rcs::testing
