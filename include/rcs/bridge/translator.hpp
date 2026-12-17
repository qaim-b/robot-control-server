// The bridge's protocol logic: controller state in, viewer messages out; viewer commands in,
// controller requests out; controller replies in, acks and errors out.
//
// No sockets and no threads: the event loop (bridge.hpp) feeds it and gives it a Sink to write
// to, so every rule here is unit-tested with a fake sink (tests/bridge/test_translator.cpp).
//
// Timeline. Viewer messages carry `t` in seconds. It is the controller's own sample time
// (state.timestamp_ns, CLOCK_MONOTONIC on the server) minus the timestamp of the first sample
// the bridge saw, so all viewers share one timeline that starts near 0. If the controller
// restarts (its sequence goes backwards) the timeline starts again at 0, and the viewer, seeing
// `t` go back, clears its history (FORMAT.md 3.1). Events are stamped with the controller time
// at which the bridge sent the command: the newest sample's time plus the time since it
// arrived.
//
// Streaming. States arrive at the API's publish rate (250 Hz by default). The bridge keeps the
// newest one and, on a `stream_hz` timer (60 Hz), runs forward kinematics and sends one `state`
// message if a new sample arrived since the last one. `status` goes out on a `status_hz` timer
// and at once on every change of state, job or fault.
//
// Commands (FORMAT.md 3.2). The bridge checks the viewer's rules against the newest state before
// it involves the controller, then the controller has the last word (BUSY -> busy, REJECTED ->
// rejected):
//   send_job  idle only, and no job of ours just accepted        -> PickPlace{box id}
//   stop      planning or moving                                  -> Stop
//   estop     always; never gated, never queued                   -> EStop (its own socket)
//   reset     estop or fault with every |qd| <= still_qd          -> Reset; idle -> no-op ack
// Emergency stops in a batch of viewer messages are handled before everything else in it, and
// an EStop already waiting for its reply absorbs later ones (one reply answers them all).
// A request with no reply within request_timeout is resent with the same bytes and id (the
// server's idempotency cache answers a duplicate from its cache), up to request_attempts sends;
// then the viewer gets `unavailable`.
//
// Heartbeat (M5). The controller stops a job whose client goes quiet (its motion watchdog, fed by
// Ping). While at least one viewer is connected the bridge sends a Ping every `heartbeat`; with
// no viewer it stops, so closing the last viewer stops the job it started within the
// controller's heartbeat timeout. Pings use ids from kHeartbeatIdBase up, never retried.
//
// Items (M5). With hello.item_bodies set, each state message carries the poses of those bodies
// after the arm's, from the controller's state (`items`, in the same order). A state with fewer
// item poses than that is not streamed (a viewer ignores a message with the wrong number of
// poses anyway), and counted.
#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "rcs/api/codec.hpp"
#include "rcs/api/protocol.hpp"
#include "rcs/bridge/kinematics.hpp"
#include "rcs/bridge/live_protocol.hpp"
#include "rcs/bridge/metrics.hpp"

namespace rcs::bridge {

using Clock = std::chrono::steady_clock;
using ViewerId = std::uint64_t;

// Which DEALER socket a request goes out on. Emergency stops have their own connection to the
// controller, so they never wait behind other requests in a ZeroMQ or TCP queue.
enum class Channel : std::uint8_t { kCommands = 0, kEStop = 1 };

// kStream messages (state, periodic status) may be skipped for a viewer that has not yet taken
// the previous ones; kReliable messages (hello, ack, error, event, status change) never are.
enum class MessageClass : std::uint8_t { kReliable, kStream };

class TranslatorSink {
 public:
  virtual ~TranslatorSink() = default;
  virtual void send(ViewerId viewer, std::string_view text, MessageClass cls) = 0;
  virtual void broadcast(std::string_view text, MessageClass cls) = 0;
  // Hands an encoded request to ZeroMQ without blocking. false = not queued (no connection).
  virtual bool send_request(Channel channel, api::ByteView bytes) = 0;
};

struct TranslatorConfig {
  live::HelloInfo hello;  // hello.items also maps item name -> box id (its index)
  double stream_hz = 60.0;
  double status_hz = 5.0;
  std::chrono::milliseconds request_timeout{400};  // per attempt
  int request_attempts = 3;
  // After an accepted send_job, the bridge answers busy until the job shows up in the state
  // stream (or this long has passed: a job can finish between two samples).
  std::chrono::milliseconds job_settle{250};
  // No state for this long: status "offline".
  std::chrono::milliseconds stale_after{1000};
  double still_qd = 0.01;         // rad/s; the arm is still when every |qd| is at or below this
  std::size_t max_inflight = 32;  // controller requests waiting for a reply
  std::string api_endpoint;       // for messages only
  // Ping the controller this often while a viewer is connected; 0 = never.
  std::chrono::milliseconds heartbeat{0};
};

inline constexpr std::uint64_t kHeartbeatIdBase = std::uint64_t{1} << 62;

struct Incoming {
  ViewerId viewer = 0;
  std::string text;
  bool binary = false;
  Clock::time_point received{};
};

class Translator {
 public:
  Translator(TranslatorConfig config, TranslatorSink& sink, BridgeMetrics& metrics);

  // A viewer finished the WebSocket handshake: send it hello and the current status.
  void viewer_opened(ViewerId viewer, Clock::time_point now);
  // A viewer went away. Its commands still in flight complete, but their answers go nowhere.
  void viewer_closed(ViewerId viewer);

  // Messages read from the viewers in one pass of the event loop. Emergency stops go first.
  void on_viewer_messages(std::span<const Incoming> batch, Clock::time_point now);
  void on_state(const api::RobotStateSnapshot& s, Clock::time_point now);
  void on_reply(Channel channel, api::ByteView bytes, Clock::time_point now);
  // Timers: stream, status, request retries and timeouts.
  void on_tick(Clock::time_point now);
  // The next time on_tick has something to do.
  Clock::time_point next_deadline() const;

  // For tests and logs.
  std::optional<api::RobotMode> mode() const;
  std::size_t inflight() const noexcept { return inflight_.size(); }
  std::size_t viewers() const noexcept { return viewers_; }
  double timeline(std::uint64_t timestamp_ns) const;

 private:
  struct Waiter {
    ViewerId viewer = 0;
    std::string id;
    Clock::time_point received{};
  };
  struct Pending {
    std::uint64_t api_id = 0;
    Channel channel = Channel::kCommands;
    live::Cmd cmd = live::Cmd::kEStop;
    api::Bytes bytes;
    std::vector<Waiter> waiters;
    int attempts = 0;
    Clock::time_point deadline{};
    double t_sent = 0.0;  // controller time when first sent (event timestamps)
    bool mode_was_estop = false;
    std::string item;  // send_job
  };

  void handle(const live::Command& c, const Waiter& w, Clock::time_point now);
  void forward(live::Cmd cmd, const api::Command& api_cmd, Channel ch, const Waiter& w,
               const std::string& item, Clock::time_point now);
  void answer_ack(const Waiter& w, live::Cmd cmd, const std::optional<std::string>& job,
                  bool forwarded, Clock::time_point now);
  void answer_error(const Waiter& w, live::Cmd cmd, std::string_view code, std::string message,
                    bool forwarded, Clock::time_point now);
  void complete(Pending& p, const api::Reply& reply, Clock::time_point now);
  void stream_state();
  void send_heartbeat(Clock::time_point now);
  void send_status(MessageClass cls, std::optional<ViewerId> to = {});
  std::string status_text() const;
  void check_status_change();
  bool stale(Clock::time_point now) const;
  double server_time(Clock::time_point now) const;
  bool job_running() const;

  TranslatorConfig cfg_;
  TranslatorSink& sink_;
  BridgeMetrics& metrics_;
  Clock::duration stream_period_;
  Clock::duration status_period_;

  // Newest controller state.
  std::optional<api::RobotStateSnapshot> latest_;
  Clock::time_point latest_rx_{};
  bool offline_ = true;
  std::uint64_t epoch_ns_ = 0;
  std::uint64_t streamed_seq_ = 0;  // newest sequence sent to viewers (0 = none yet)
  double streamed_t_ = -1.0;
  bool have_streamed_ = false;
  std::array<Eigen::Quaterniond, Ur5eKinematics::kNumBodies> last_quat_{};
  Ur5eKinematics::Result fk_;
  std::array<live::ItemPose, api::kMaxStateItems> items_{};  // sign-continuous item poses
  std::uint64_t items_missing_seq_ = 0;  // last sequence counted in states_without_items

  // Heartbeat.
  std::size_t viewers_ = 0;
  Clock::time_point next_heartbeat_{};
  std::uint64_t next_heartbeat_id_ = kHeartbeatIdBase;

  // What the last status said, to send a new one when it changes.
  std::string last_status_key_;
  std::optional<api::RobotMode> last_mode_;

  Clock::time_point next_stream_{};
  Clock::time_point next_status_{};

  std::uint64_t next_api_id_ = 1;
  std::deque<Pending> inflight_;
  std::optional<std::uint64_t> settling_job_;  // accepted send_job not yet seen in the stream
  Clock::time_point settling_until_{};
  Clock::time_point last_estop_sent_{};
  bool estop_sent_ever_ = false;
  // API job id -> the item this bridge sent it for (bounded: oldest entries are dropped).
  std::unordered_map<std::uint64_t, std::string> job_items_;
  std::deque<std::uint64_t> job_order_;
};

}  // namespace rcs::bridge
