#include "demo_client.hpp"

#include <chrono>

#include "rcs/common/log.hpp"

namespace rcs::app {

using safety::State;

DemoClient::DemoClient(control::ControlCycle& cycle, double speed) : cycle_(cycle), speed_(speed) {}

DemoClient::~DemoClient() {
  stop();
}

void DemoClient::start() {
  stop_.store(false);
  thread_ = std::thread([this] { run(); });
}

void DemoClient::stop() {
  stop_.store(true);
  if (thread_.joinable()) {
    thread_.join();
  }
}

bool DemoClient::idle_for(double seconds) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end) {
    if (stop_.load()) {
      return false;
    }
    if (beating_) {
      cycle_.heartbeat();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return !stop_.load();
}

bool DemoClient::wait_for(State state, double timeout_s) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (cycle_.state() != state) {
    if (std::chrono::steady_clock::now() > end) {
      log::warn("demo: still %s after %.1f s, expected %s", safety::to_string(cycle_.state()),
                timeout_s, safety::to_string(state));
      return !stop_.load();
    }
    if (!idle_for(0.01)) {
      return false;
    }
  }
  return !stop_.load();
}

void DemoClient::send(control::RequestKind kind) {
  control::ControlRequest r;
  r.kind = kind;
  r.id = next_id_++;
  if (!cycle_.submit(r)) {
    log::warn("demo: request ring full, %s dropped", control::to_string(kind));
  }
}

void DemoClient::move(double sign, double cruise_s) {
  // Every joint at a different fraction of its limit, so the synchronised ramps and stops
  // differ per joint.
  static constexpr driver::JointVector kShape{1.0, -0.8, 0.6, 1.0, -0.5, 0.3};
  control::ControlRequest r;
  r.kind = control::RequestKind::kMove;
  r.id = next_id_++;
  for (std::size_t i = 0; i < driver::kNumJoints; ++i) {
    r.jog.velocity[i] = sign * speed_ * kShape[i] * cycle_.config().velocity_limit[i];
  }
  r.jog.cruise_s = cruise_s;
  if (!cycle_.submit(r)) {
    log::warn("demo: request ring full, move dropped");
  }
}

void DemoClient::run() {
  log::info("demo: client started (jogs at %.0f %% of the velocity limits)", speed_ * 100.0);
  while (!stop_.load()) {
    // 1. Out and back.
    if (!idle_for(0.3)) break;
    log::info("demo: jog out and back");
    move(+1.0, 0.6);
    if (!wait_for(State::kMoving, 1.0) || !wait_for(State::kIdle, 5.0)) break;
    move(-1.0, 0.6);
    if (!wait_for(State::kMoving, 1.0) || !wait_for(State::kIdle, 5.0)) break;

    // 2. The client goes silent mid-motion: the watchdog must stop the arm.
    if (!idle_for(0.3)) break;
    log::info("demo: heartbeat loss mid-motion (client goes silent)");
    move(+1.0, 3.0);
    if (!wait_for(State::kMoving, 1.0) || !idle_for(0.6)) break;
    beating_ = false;
    const bool stopped = wait_for(State::kStopping, 2.0) && wait_for(State::kIdle, 5.0);
    beating_ = true;
    if (!stopped) break;

    // 3. EStop mid-motion, then Reset.
    if (!idle_for(0.3)) break;
    log::info("demo: EStop mid-motion, then Reset");
    move(-1.0, 3.0);
    if (!wait_for(State::kMoving, 1.0) || !idle_for(0.6)) break;
    send(control::RequestKind::kEStop);
    if (!wait_for(State::kEStop, 1.0) || !idle_for(0.4)) break;
    send(control::RequestKind::kReset);
    if (!wait_for(State::kIdle, 3.0)) break;

    // 4. A normal Stop request mid-motion.
    if (!idle_for(0.3)) break;
    log::info("demo: Stop request mid-motion");
    move(+1.0, 3.0);
    if (!wait_for(State::kMoving, 1.0) || !idle_for(0.4)) break;
    send(control::RequestKind::kStop);
    if (!wait_for(State::kIdle, 3.0)) break;
  }
  log::info("demo: client stopped");
}

}  // namespace rcs::app
