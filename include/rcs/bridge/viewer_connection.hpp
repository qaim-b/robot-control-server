// One viewer's TCP connection: the HTTP upgrade, WebSocket framing, and a bounded outgoing
// backlog. Non-blocking throughout: the event loop calls on_readable()/on_writable() when poll()
// says so, and nothing here ever waits.
//
// Outgoing policy (a slow viewer never blocks the loop or other viewers):
//   - Every message is written to the socket at once; whatever the kernel does not take stays
//     in this connection's backlog and goes out on POLLOUT.
//   - kStream messages (state, periodic status) are skipped while the backlog is not empty. So
//     a viewer that falls behind holds at most one partly sent stream frame in user space (plus
//     the kernel's socket buffer, which ConnectionConfig::sndbuf_bytes caps), and gets the
//     newest state when it catches up. Skips are counted (rcs_bridge_frames_dropped_total).
//   - kReliable messages (hello, ack, error, event, status change, pong, close) are always
//     queued, up to max_backlog_bytes. A viewer whose backlog would pass that cap is
//     disconnected (rcs_bridge_viewers_disconnected_slow_total): it has stopped reading.
//
// Closing (RFC 6455 section 7): on the peer's Close the connection answers with a Close (the
// peer's code), on a protocol error it sends a Close with the error's code; then, once the
// backlog is written, it half-closes (shutdown SHUT_WR) and reads until the peer closes or
// close_timeout passes ("lingering close", so the last frames are not lost to a TCP reset).
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "rcs/bridge/translator.hpp"
#include "rcs/bridge/ws_frame.hpp"
#include "rcs/bridge/ws_handshake.hpp"

namespace rcs::bridge {

struct ConnectionConfig {
  ws::HandshakeConfig handshake;
  std::size_t max_message_bytes = 16 * 1024;    // incoming; larger -> close 1009
  std::size_t max_backlog_bytes = 1024 * 1024;  // outgoing, unsent; passing it disconnects
  std::chrono::milliseconds handshake_timeout{5000};
  std::chrono::milliseconds close_timeout{1000};
  int sndbuf_bytes = 64 * 1024;  // SO_SNDBUF; 0 = kernel default (autotuned, can grow to MBs)
};

class ViewerConnection {
 public:
  enum class State : std::uint8_t {
    kHandshake,  // waiting for the HTTP request
    kOpen,       // WebSocket open
    kClosing,    // a Close was sent or received, or the handshake was refused: finishing up
    kClosed,     // done; the event loop destroys it
  };
  enum class SendResult : std::uint8_t { kQueued, kDropped, kDisconnected, kNotOpen };

  // Takes ownership of `fd` (a connected, non-blocking TCP socket).
  ViewerConnection(int fd, ViewerId id, std::string peer, const ConnectionConfig& config,
                   Clock::time_point now);
  ~ViewerConnection();
  ViewerConnection(const ViewerConnection&) = delete;
  ViewerConnection& operator=(const ViewerConnection&) = delete;

  int fd() const noexcept { return fd_; }
  ViewerId id() const noexcept { return id_; }
  State state() const noexcept { return state_; }
  const std::string& peer() const noexcept { return peer_; }
  const std::string& origin() const noexcept { return origin_; }

  // Reads what is available (at most 64 KiB per call, for fairness between viewers) and appends
  // each complete text or binary message to `out`. Pings, closes and protocol errors are
  // handled here.
  void on_readable(Clock::time_point now, std::vector<Incoming>& out);
  void on_writable(Clock::time_point now);
  bool wants_write() const noexcept { return out_pos_ < out_.size(); }
  // Handshake and closing timeouts.
  void on_timer(Clock::time_point now);
  Clock::time_point deadline() const noexcept;

  // Queues one complete, encoded frame (see the policy above).
  SendResult send_frame(std::string_view frame, MessageClass cls, Clock::time_point now);
  // Starts the closing handshake (open connections) or closes at once (others).
  void close(std::uint16_t code, std::string_view reason, Clock::time_point now);

  std::size_t backlog() const noexcept { return out_.size() - out_pos_; }
  // Set once each, for the event loop to log and count.
  bool take_opened() noexcept { return std::exchange(opened_, false); }
  std::optional<int> take_rejected() noexcept { return std::exchange(rejected_, std::nullopt); }
  const std::string& close_reason() const noexcept { return close_reason_; }
  bool disconnected_slow() const noexcept { return slow_; }

 private:
  void consume(const char* data, std::size_t n, Clock::time_point now, std::vector<Incoming>& out);
  void drain_frames(Clock::time_point now, std::vector<Incoming>& out);
  void queue_raw(std::string_view bytes);
  void send_close(std::uint16_t code, std::string_view reason, Clock::time_point now);
  void flush(Clock::time_point now);
  void finish(std::string reason);  // close the socket now

  int fd_;
  ViewerId id_;
  std::string peer_;
  std::string origin_;
  const ConnectionConfig& config_;
  State state_ = State::kHandshake;
  std::string handshake_buf_;
  ws::Decoder decoder_;
  std::string out_;
  std::size_t out_pos_ = 0;
  Clock::time_point handshake_deadline_;
  Clock::time_point close_deadline_{Clock::time_point::max()};
  bool close_sent_ = false;
  bool close_received_ = false;
  bool shutdown_after_flush_ = false;  // half-close once the backlog is written
  bool write_shut_ = false;            // SHUT_WR done; now only draining until the peer closes
  bool refused_ = false;               // handshake refused: discard whatever else arrives
  bool opened_ = false;
  bool slow_ = false;
  std::optional<int> rejected_;
  std::string close_reason_;
};

}  // namespace rcs::bridge
