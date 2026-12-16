// The API's request logic with no sockets: bytes in, reply bytes out.
//
//   decode -> idempotency lookup -> validate -> dispatch to CommandSink/StateSource -> encode
//   -> cache the reply (motion/control commands with a definitive outcome only)
//
// ApiServer calls handle() for every ROUTER message; unit tests call it directly. Owned and used
// by one thread (the API thread); only stats() may be read from other threads.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <string_view>

#include "rcs/api/backend.hpp"
#include "rcs/api/codec.hpp"
#include "rcs/api/idempotency_cache.hpp"
#include "rcs/api/validation.hpp"

namespace rcs::api {

struct HandlerStats {
  std::uint64_t requests = 0;
  std::array<std::uint64_t, kNumErrorCodes> replies_by_code{};
  std::uint64_t cache_hits = 0;   // retries answered from the cache
  std::uint64_t sink_calls = 0;   // calls into CommandSink
  std::uint64_t state_reads = 0;  // calls into StateSource for GetState

  std::uint64_t replies(ErrorCode c) const noexcept {
    return replies_by_code[static_cast<std::size_t>(c)];
  }
};

class RequestHandler {
 public:
  using Clock = IdempotencyCache::Clock;

  struct Config {
    ValidationLimits limits;
    IdempotencyCache::Config cache;
  };

  RequestHandler(Config config, CommandSink& sink, StateSource& state);

  // Handle one request from client `identity` (the ZeroMQ routing id). Always produces a reply.
  void handle(std::string_view identity, ByteView request, Bytes& reply_out);

  // Error reply for a request that could not even be framed (e.g. wrong number of frames).
  void make_error_reply(ErrorCode code, std::string_view message, Bytes& reply_out);

  HandlerStats stats() const noexcept;
  const IdempotencyCache& cache() const noexcept { return cache_; }

  // Test hook: replace the clock used for cache expiry.
  void set_clock(std::function<Clock::time_point()> clock) { clock_ = std::move(clock); }

 private:
  void finish(const Reply& reply, Bytes& reply_out);
  Reply dispatch(const Request& req);

  Config config_;
  CommandSink& sink_;
  StateSource& state_;
  IdempotencyCache cache_;
  std::function<Clock::time_point()> clock_;

  // Written by the API thread, read by anyone (relaxed: monotonic counters, no ordering needed).
  std::atomic<std::uint64_t> requests_{0};
  std::array<std::atomic<std::uint64_t>, kNumErrorCodes> replies_by_code_{};
  std::atomic<std::uint64_t> cache_hits_{0};
  std::atomic<std::uint64_t> sink_calls_{0};
  std::atomic<std::uint64_t> state_reads_{0};
};

}  // namespace rcs::api
