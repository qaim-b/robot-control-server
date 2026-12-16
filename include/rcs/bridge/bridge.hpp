// rcs_bridge: a ZeroMQ client of the controller API on one side, a WebSocket server for the
// browser viewer on the other (amc viewer/FORMAT.md section 3, "The live stream").
//
// One thread, one zmq_poll() over everything:
//   - a SUB socket on the API's state stream (PUB);
//   - two DEALER sockets on the API's ROUTER: one for commands, one only for emergency stops,
//     so an EStop never waits behind another request in a ZeroMQ or TCP queue;
//   - the listening TCP socket and every viewer's socket;
//   - an eventfd for stop() and, optionally, a caller's fd (rcs_bridge passes a signalfd).
// The poll timeout is the next timer deadline (stream, status, request retries, handshake and
// close timeouts), so the loop sleeps when there is nothing to do.
//
// Each pass: read viewer input (emergency stops in it are handled first), take controller
// replies, take states, accept connections, write pending output, run the timers. Nothing in a
// pass blocks: sockets are non-blocking, ZeroMQ sends use ZMQ_DONTWAIT and ZMQ_IMMEDIATE (a
// request is refused at once when there is no connection, rather than queued for a controller
// that may come back much later), and a slow viewer only ever affects itself
// (viewer_connection.hpp).
//
// The metrics exporter (rcs/obs MetricsHttpServer, run by the app) is the only other thread: it
// reads the counters, it never touches the loop's state.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "rcs/bridge/metrics.hpp"
#include "rcs/bridge/translator.hpp"
#include "rcs/bridge/viewer_connection.hpp"

namespace zmq {
class context_t;
class socket_t;
}  // namespace zmq

namespace rcs::bridge {

struct BridgeConfig {
  std::string api_endpoint = "tcp://127.0.0.1:5555";    // the API's ROUTER
  std::string state_endpoint = "tcp://127.0.0.1:5556";  // the API's PUB
  std::string listen_host = "0.0.0.0";
  int listen_port = 8765;        // 0 = any free port (see port())
  std::size_t max_viewers = 32;  // connections, handshaking ones included; more get a 503
  ConnectionConfig connection;
  TranslatorConfig translator;  // translator.api_endpoint is set from api_endpoint
};

class Bridge final : private TranslatorSink {
 public:
  Bridge(BridgeConfig config, obs::MetricsRegistry& registry);
  ~Bridge() override;
  Bridge(const Bridge&) = delete;
  Bridge& operator=(const Bridge&) = delete;

  // Binds the WebSocket port and connects (asynchronously, as ZeroMQ does) to the controller.
  // Throws std::runtime_error if the port cannot be bound.
  void start();
  int port() const noexcept { return port_; }

  // Runs the event loop until stop() is called or `stop_fd` (if >= 0) becomes readable. Then
  // sends every viewer a Close (1001, going away), waits up to 1 s for the closing handshakes,
  // and returns. May run on another thread than start() (ZeroMQ sockets may move between
  // threads across a full memory barrier, which starting a thread provides).
  void run(int stop_fd = -1);
  // Thread-safe and async-signal-safe: writes to an eventfd.
  void stop() noexcept;

  const BridgeMetrics& metrics() const noexcept { return metrics_; }

 private:
  // TranslatorSink
  void send(ViewerId viewer, std::string_view text, MessageClass cls) override;
  void broadcast(std::string_view text, MessageClass cls) override;
  bool send_request(Channel channel, api::ByteView bytes) override;

  void accept_viewers(Clock::time_point now);
  void read_viewers(const std::vector<std::size_t>& readable, Clock::time_point now);
  void drain_replies(zmq::socket_t& socket, Channel channel, Clock::time_point now);
  void drain_states(Clock::time_point now);
  void reap();
  void count(ViewerConnection::SendResult r, MessageClass cls);
  void shutdown_viewers();

  BridgeConfig config_;
  BridgeMetrics metrics_;
  Translator translator_;
  std::unique_ptr<zmq::context_t> ctx_;
  std::unique_ptr<zmq::socket_t> sub_;
  std::unique_ptr<zmq::socket_t> commands_;
  std::unique_ptr<zmq::socket_t> estop_;
  int listen_fd_ = -1;
  int wake_fd_ = -1;
  int port_ = -1;
  ViewerId next_viewer_ = 1;
  std::vector<std::unique_ptr<ViewerConnection>> viewers_;
  std::vector<Incoming> batch_;
  std::string frame_;        // scratch for encoding
  Clock::time_point now_{};  // time of the current loop pass (for the sink callbacks)
};

}  // namespace rcs::bridge
