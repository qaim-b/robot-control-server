// Small synchronous C++ client for the API (used by rcs_cli and the integration tests).
//
// One DEALER socket with a stable routing id (the server's idempotency key includes it). call()
// sends the request, waits up to `timeout` for the reply with the same id, and on timeout resends
// the *same bytes with the same id* up to `attempts` times in total, so a retry after a lost reply
// is answered from the server's cache instead of being executed twice. Replies whose id does not
// match (late replies to earlier attempts) are discarded.
//
// Not thread-safe (it owns a ZeroMQ socket): use one Client per thread.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "rcs/api/codec.hpp"
#include "rcs/api/protocol.hpp"

namespace zmq {
class context_t;
class socket_t;
}  // namespace zmq

namespace rcs::api {

class ClientTimeout : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

class Client {
 public:
  struct Options {
    std::chrono::milliseconds timeout{1000};  // per attempt
    int attempts = 3;                         // total sends of the same request
    std::string routing_id;                   // empty = random "rcs-cpp-<hex>"
  };

  Client(zmq::context_t& ctx, const std::string& endpoint, Options options);
  Client(zmq::context_t& ctx, const std::string& endpoint);
  ~Client();
  Client(const Client&) = delete;
  Client& operator=(const Client&) = delete;

  // Send `cmd` with a fresh request id. Throws ClientTimeout if no reply after all attempts.
  Reply call(const Command& cmd);
  // Send with an explicit id (to demonstrate or test idempotent retries).
  Reply call(std::uint64_t id, const Command& cmd);
  // Send already-encoded bytes and wait for the reply carrying `expect_id` (or, if `expect_id` is
  // empty, the first reply). For protocol tests (bad versions, unknown commands, garbage).
  Reply call_raw(ByteView bytes, std::optional<std::uint64_t> expect_id);

  std::uint64_t next_id() noexcept { return next_id_++; }
  const std::string& routing_id() const noexcept { return routing_id_; }
  std::uint64_t attempts_sent() const noexcept { return attempts_sent_; }
  std::uint64_t stale_replies() const noexcept { return stale_replies_; }

 private:
  Options options_;
  std::string routing_id_;
  std::unique_ptr<zmq::socket_t> socket_;
  std::uint64_t next_id_ = 1;
  std::uint64_t attempts_sent_ = 0;
  std::uint64_t stale_replies_ = 0;
  Bytes buffer_;
};

// SUB socket on the state stream. With `conflate` (default) ZeroMQ keeps only the newest message,
// so a slow reader always sees the latest state instead of a backlog.
class StateSubscriber {
 public:
  StateSubscriber(zmq::context_t& ctx, const std::string& endpoint, bool conflate = true);
  ~StateSubscriber();
  StateSubscriber(const StateSubscriber&) = delete;
  StateSubscriber& operator=(const StateSubscriber&) = delete;

  // Next state, or nullopt on timeout. Messages that fail to decode are skipped and counted.
  std::optional<RobotStateSnapshot> receive(std::chrono::milliseconds timeout);
  std::uint64_t decode_errors() const noexcept { return decode_errors_; }

 private:
  std::unique_ptr<zmq::socket_t> socket_;
  std::uint64_t decode_errors_ = 0;
};

}  // namespace rcs::api
