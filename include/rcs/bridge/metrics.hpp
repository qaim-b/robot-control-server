// rcs_bridge's Prometheus series, registered in the existing metrics registry (rcs/obs) and
// served by the existing exporter (MetricsHttpServer, GET /metrics).
//
// Every series is written by the bridge's single event-loop thread and read by the exporter's
// thread: counters and gauges are relaxed atomics, histograms have one writer (rcs/obs).
#pragma once

#include <array>

#include "rcs/bridge/live_protocol.hpp"
#include "rcs/obs/metrics.hpp"

namespace rcs::bridge {

struct BridgeMetrics {
  explicit BridgeMetrics(obs::MetricsRegistry& registry);

  // Viewers.
  obs::Gauge& viewers;                      // open WebSocket connections
  obs::Counter& connections;                // handshakes accepted
  obs::Counter& handshakes_rejected;        // HTTP errors sent instead of a 101
  obs::Counter& viewers_disconnected_slow;  // closed because their unsent backlog passed the cap
  obs::Counter& frames_sent_stream;         // state frames and periodic status queued
  obs::Counter& frames_sent_reliable;       // hello, acks, errors, events, status changes
  obs::Counter& frames_dropped;             // stream frames skipped for a viewer still sending

  // Controller side.
  obs::Counter& states_received;       // state messages from the API's PUB stream
  obs::Counter& states_streamed;       // state messages built for viewers (before the fan-out)
  obs::Counter& api_timeouts;          // requests that got no reply after every attempt
  obs::Counter& api_retries;           // resends of a request after a per-attempt timeout
  obs::Counter& api_send_failures;     // requests ZeroMQ would not take (no connection)
  obs::Counter& api_stale_replies;     // replies to requests no longer waiting (or undecodable)
  obs::Counter& heartbeats_sent;       // Pings that feed the controller's motion watchdog (M5)
  obs::Counter& heartbeat_replies;     // their replies
  obs::Counter& states_without_items;  // states not streamed: fewer item poses than hello lists

  // Commands, per live::Cmd: viewer message received -> answer queued, for commands that went
  // to the controller; and the number of acks and errors (all commands).
  std::array<obs::Histogram*, live::kNumCmds> command_latency{};
  std::array<obs::Counter*, live::kNumCmds> commands_ack{};
  std::array<obs::Counter*, live::kNumCmds> commands_error{};
};

}  // namespace rcs::bridge
