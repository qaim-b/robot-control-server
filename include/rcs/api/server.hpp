// ZeroMQ front end of the API: one thread owns a ROUTER socket (requests) and a PUB socket
// (state stream). ZeroMQ sockets are not thread-safe, so no other thread ever touches them.
//
// The API thread blocks in zmq_poll() on three things and nothing else:
//   - the ROUTER socket            -> handle up to `max_batch` requests, reply to each;
//   - a timerfd (publish period)   -> read one StateSource snapshot, publish it unless its
//                                     sequence has not advanced (StatePublisher); never blocks:
//                                     PUB drops for a subscriber whose queue is at its HWM;
//   - an eventfd (stop request)    -> leave the loop, close sockets with linger 0, exit.
// So stop() wakes the thread at once and shutdown cannot hang.
#pragma once

#include <atomic>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "rcs/api/backend.hpp"
#include "rcs/api/request_handler.hpp"
#include "rcs/api/state_publisher.hpp"

namespace zmq {
class context_t;
}

namespace rcs::api {

struct ApiServerConfig {
  std::string router_endpoint = "tcp://*:5555";  // ZeroMQ endpoint syntax; port "*" = ephemeral
  std::string pub_endpoint = "tcp://*:5556";     // empty = no state stream
  double publish_rate_hz = 250.0;                // state messages per second; <= 0 disables

  // PUB backpressure: per subscriber, at most `pub_sndhwm` messages queue inside ZeroMQ, plus at
  // most `pub_sndbuf_bytes` in the kernel socket buffer (tcp). Beyond that PUB drops messages for
  // that subscriber only. The server never blocks and its memory stays bounded.
  int pub_sndhwm = 64;
  int pub_sndbuf_bytes = 128 * 1024;  // 0 = OS default (autotuned, can grow to MBs)

  int router_rcvhwm = 1000;     // per client
  int router_sndhwm = 1000;     // per client; ROUTER drops replies to a client that never reads
  std::size_t max_batch = 256;  // requests handled per wake-up before the publish timer is checked

  RequestHandler::Config handler;
};

struct ApiServerStats {
  HandlerStats handler;
  std::uint64_t published = 0;  // state messages handed to the PUB socket
  // Timer ticks that produced no message: late expirations folded into one publish, and ticks
  // whose snapshot had not advanced past the last published sequence. published +
  // publish_ticks_missed = timer ticks.
  std::uint64_t publish_ticks_missed = 0;
  std::uint64_t bad_envelopes = 0;  // ROUTER messages with an unexpected frame layout
};

class ApiServer {
 public:
  // `ctx` = nullptr: the server owns its own context. Pass a context to use inproc:// endpoints
  // shared with in-process clients (tests).
  ApiServer(ApiServerConfig config, CommandSink& sink, StateSource& state,
            zmq::context_t* ctx = nullptr);
  ~ApiServer();  // stop()

  ApiServer(const ApiServer&) = delete;
  ApiServer& operator=(const ApiServer&) = delete;

  // Start the API thread. Sockets are created and bound on that thread; start() returns once they
  // are bound, or throws std::runtime_error if binding failed.
  void start();
  // Wake the API thread, join it. Idempotent; safe to call without start().
  void stop();
  bool running() const noexcept { return running_.load(std::memory_order_acquire); }

  // Resolved endpoints after start() (e.g. the real port when bound to tcp://127.0.0.1:*).
  const std::string& router_endpoint() const noexcept { return bound_router_; }
  const std::string& pub_endpoint() const noexcept { return bound_pub_; }

  ApiServerStats stats() const noexcept;

 private:
  void run(std::promise<void>& started) noexcept;

  ApiServerConfig config_;
  RequestHandler handler_;
  StatePublisher publisher_;
  std::unique_ptr<zmq::context_t> owned_ctx_;
  zmq::context_t* ctx_;

  std::thread thread_;
  int wake_fd_ = -1;  // eventfd written by stop()
  std::atomic<bool> running_{false};
  std::string bound_router_;
  std::string bound_pub_;

  std::atomic<std::uint64_t> bad_envelopes_{0};
};

}  // namespace rcs::api
