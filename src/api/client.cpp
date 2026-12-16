#include "rcs/api/client.hpp"

#include <algorithm>
#include <cstdio>
#include <random>
#include <zmq.hpp>

namespace rcs::api {

namespace {

using SteadyClock = std::chrono::steady_clock;

std::string random_routing_id(const char* prefix) {
  std::random_device rd;
  const std::uint64_t v = (static_cast<std::uint64_t>(rd()) << 32) ^ rd();
  char hex[17];
  std::snprintf(hex, sizeof hex, "%016llx", static_cast<unsigned long long>(v));
  return std::string(prefix) + hex;
}

ByteView view(const zmq::message_t& m) noexcept {
  return {static_cast<const std::uint8_t*>(m.data()), m.size()};
}

// Wait up to `timeout` for the socket to become readable.
bool wait_readable(zmq::socket_t& s, std::chrono::milliseconds timeout) {
  zmq_pollitem_t item{s.handle(), 0, ZMQ_POLLIN, 0};
  const long ms = std::max<long>(0, timeout.count());
  const int rc = ::zmq_poll(&item, 1, ms);
  return rc > 0 && (item.revents & ZMQ_POLLIN) != 0;
}

}  // namespace

Client::Client(zmq::context_t& ctx, const std::string& endpoint)
    : Client(ctx, endpoint, Options{}) {}

Client::Client(zmq::context_t& ctx, const std::string& endpoint, Options options)
    : options_(std::move(options)) {
  routing_id_ = options_.routing_id.empty() ? random_routing_id("rcs-cpp-") : options_.routing_id;
  socket_ = std::make_unique<zmq::socket_t>(ctx, zmq::socket_type::dealer);
  socket_->set(zmq::sockopt::routing_id, routing_id_);
  socket_->set(zmq::sockopt::linger, 0);
  socket_->connect(endpoint);
}

Client::~Client() = default;

Reply Client::call(const Command& cmd) {
  return call(next_id(), cmd);
}

Reply Client::call(std::uint64_t id, const Command& cmd) {
  Request req;
  req.id = id;
  req.command = cmd;
  encode_request(req, buffer_);
  return call_raw(buffer_, id);
}

Reply Client::call_raw(ByteView bytes, std::optional<std::uint64_t> expect_id) {
  const int attempts = std::max(1, options_.attempts);
  for (int attempt = 0; attempt < attempts; ++attempt) {
    // Same bytes, same id on every attempt: the server deduplicates.
    (void)socket_->send(zmq::buffer(bytes.data(), bytes.size()), zmq::send_flags::dontwait);
    ++attempts_sent_;
    const auto deadline = SteadyClock::now() + options_.timeout;
    for (;;) {
      const auto left = std::chrono::ceil<std::chrono::milliseconds>(deadline - SteadyClock::now());
      if (left.count() <= 0 || !wait_readable(*socket_, left)) break;
      zmq::message_t msg;
      if (!socket_->recv(msg, zmq::recv_flags::dontwait)) continue;
      for (bool more = msg.more(); more;) {  // a well-formed reply has one frame; drop extras
        zmq::message_t extra;
        if (!socket_->recv(extra, zmq::recv_flags::none)) break;
        more = extra.more();
      }
      auto d = decode_reply(view(msg));
      if (!d) {
        ++stale_replies_;
        continue;
      }
      // A reply without an id is the server saying it could not read our request: it is ours.
      if (!expect_id || !d.value->id || *d.value->id == *expect_id) return std::move(*d.value);
      ++stale_replies_;  // late reply to an earlier request
    }
  }
  throw ClientTimeout("no reply after " + std::to_string(attempts) + " attempt(s) of " +
                      std::to_string(options_.timeout.count()) + " ms");
}

StateSubscriber::StateSubscriber(zmq::context_t& ctx, const std::string& endpoint, bool conflate) {
  socket_ = std::make_unique<zmq::socket_t>(ctx, zmq::socket_type::sub);
  socket_->set(zmq::sockopt::linger, 0);
  if (conflate) socket_->set(zmq::sockopt::conflate, true);
  socket_->set(zmq::sockopt::subscribe, "");
  socket_->connect(endpoint);
}

StateSubscriber::~StateSubscriber() = default;

std::optional<RobotStateSnapshot> StateSubscriber::receive(std::chrono::milliseconds timeout) {
  const auto deadline = SteadyClock::now() + timeout;
  for (;;) {
    const auto left = std::chrono::ceil<std::chrono::milliseconds>(deadline - SteadyClock::now());
    if (left.count() <= 0 || !wait_readable(*socket_, left)) return std::nullopt;
    zmq::message_t msg;
    if (!socket_->recv(msg, zmq::recv_flags::dontwait)) continue;
    auto d = decode_state(view(msg));
    if (d) return *d.value;
    ++decode_errors_;
  }
}

}  // namespace rcs::api
