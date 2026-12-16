// DemoClient: an in-process stand-in for a commanding client, until M5 connects the M4 ZeroMQ
// API (src/api) to rcs_server.
//
// It runs a scripted scenario on its own (non-RT) thread, in a loop:
//   1. jog out and back            (Moving -> Idle twice, heartbeats on)
//   2. heartbeat loss mid-motion   (the client goes silent: Stopping -> Idle)
//   3. EStop mid-motion + Reset    (EStop -> Recovering -> Idle)
//   4. Stop request mid-motion     (Stopping -> Idle)
// It is the single producer of the ControlCycle's request ring, and it sends a heartbeat every
// 10 ms except during the "silent" phase. So a demo run exercises every safety path, and the
// binary log and /metrics have something to show.
#pragma once

#include <atomic>
#include <cstdint>
#include <thread>

#include "rcs/control/control_cycle.hpp"

namespace rcs::app {

class DemoClient {
 public:
  /// `speed` = fraction of the velocity limits used by the jogs (0 < speed <= 1).
  DemoClient(control::ControlCycle& cycle, double speed);
  ~DemoClient();

  DemoClient(const DemoClient&) = delete;
  DemoClient& operator=(const DemoClient&) = delete;
  DemoClient(DemoClient&&) = delete;
  DemoClient& operator=(DemoClient&&) = delete;

  void start();
  void stop();

 private:
  void run();
  /// Sleeps in 10 ms ticks, beating if enabled. Returns false if stop() was called.
  bool idle_for(double seconds);
  /// Ticks until the controller is in `state` (or the timeout). Returns false on stop().
  bool wait_for(safety::State state, double timeout_s);
  void send(control::RequestKind kind);
  void move(double sign, double cruise_s);

  control::ControlCycle& cycle_;
  double speed_;
  std::thread thread_;
  std::atomic<bool> stop_{false};
  bool beating_{true};
  std::uint64_t next_id_{1};
};

}  // namespace rcs::app
