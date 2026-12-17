#include "rcs/bridge/metrics.hpp"

#include <string>
#include <vector>

namespace rcs::bridge {

namespace {

// 50 us .. 2 s: an EStop round trip on one host is well under a millisecond; a request that
// times out after every attempt takes about 1.2 s.
std::vector<double> latency_bounds() {
  return {50e-6, 100e-6, 250e-6, 500e-6, 1e-3,   2.5e-3, 5e-3, 10e-3,
          25e-3, 50e-3,  100e-3, 250e-3, 500e-3, 1.0,    2.0};
}

constexpr const char* kFramesSentHelp =
    "WebSocket frames queued to viewers. stream: state and periodic status, skipped for a viewer "
    "that is behind; reliable: hello, acks, errors, events, status changes.";
constexpr const char* kCommandsHelp = "Viewer commands answered, by command and answer.";

}  // namespace

BridgeMetrics::BridgeMetrics(obs::MetricsRegistry& r)
    : viewers(r.gauge("rcs_bridge_viewers", "Viewers with an open WebSocket connection.")),
      connections(
          r.counter("rcs_bridge_viewer_connections_total", "WebSocket handshakes accepted.")),
      handshakes_rejected(r.counter("rcs_bridge_handshakes_rejected_total",
                                    "HTTP requests answered with an error instead of an upgrade.")),
      viewers_disconnected_slow(r.counter(
          "rcs_bridge_viewers_disconnected_slow_total",
          "Viewers disconnected because their unsent backlog of must-deliver messages passed the "
          "cap.")),
      frames_sent_stream(
          r.counter("rcs_bridge_frames_sent_total", kFramesSentHelp, {{"class", "stream"}})),
      frames_sent_reliable(
          r.counter("rcs_bridge_frames_sent_total", kFramesSentHelp, {{"class", "reliable"}})),
      frames_dropped(r.counter(
          "rcs_bridge_frames_dropped_total",
          "Stream frames not sent to a viewer because its earlier frames were still unsent.")),
      states_received(r.counter("rcs_bridge_api_states_received_total",
                                "State messages received from the controller's PUB stream.")),
      states_streamed(r.counter("rcs_bridge_states_streamed_total",
                                "State messages built for the viewers (before the fan-out).")),
      api_timeouts(r.counter("rcs_bridge_api_request_timeouts_total",
                             "Controller requests with no reply after every attempt.")),
      api_retries(r.counter("rcs_bridge_api_request_retries_total",
                            "Controller requests resent (same id) after a per-attempt timeout.")),
      api_send_failures(r.counter("rcs_bridge_api_send_failures_total",
                                  "Controller requests ZeroMQ would not queue (not connected).")),
      api_stale_replies(r.counter(
          "rcs_bridge_api_stale_replies_total",
          "Controller replies that matched no waiting request, or could not be decoded.")),
      heartbeats_sent(r.counter("rcs_bridge_heartbeats_sent_total",
                                "Pings sent to the controller while a viewer is connected (they "
                                "feed its motion watchdog).")),
      heartbeat_replies(
          r.counter("rcs_bridge_heartbeat_replies_total", "Replies to the heartbeat Pings.")),
      states_without_items(r.counter(
          "rcs_bridge_states_without_items_total",
          "Controller states not streamed because they carry fewer item poses than hello lists.")) {
  for (std::size_t i = 0; i < live::kNumCmds; ++i) {
    const std::string cmd(live::to_string(static_cast<live::Cmd>(i)));
    command_latency[i] = &r.histogram(
        "rcs_bridge_command_latency_seconds",
        "Viewer command received to answer queued, for commands sent to the controller.",
        {{"cmd", cmd}}, latency_bounds());
    commands_ack[i] =
        &r.counter("rcs_bridge_commands_total", kCommandsHelp, {{"cmd", cmd}, {"result", "ack"}});
    commands_error[i] =
        &r.counter("rcs_bridge_commands_total", kCommandsHelp, {{"cmd", cmd}, {"result", "error"}});
  }
}

}  // namespace rcs::bridge
