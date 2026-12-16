#include "rcs/api/server.hpp"

#include <pthread.h>
#include <sys/eventfd.h>
#include <sys/timerfd.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <system_error>
#include <zmq.hpp>

namespace rcs::api {

namespace {

// Owns a file descriptor.
class Fd {
 public:
  Fd() = default;
  explicit Fd(int fd) : fd_(fd) {}
  ~Fd() { reset(); }
  Fd(const Fd&) = delete;
  Fd& operator=(const Fd&) = delete;
  int get() const noexcept { return fd_; }
  bool valid() const noexcept { return fd_ >= 0; }
  void reset(int fd = -1) noexcept {
    if (fd_ >= 0) ::close(fd_);
    fd_ = fd;
  }

 private:
  int fd_ = -1;
};

ByteView view(const zmq::message_t& m) noexcept {
  return {static_cast<const std::uint8_t*>(m.data()), m.size()};
}

constexpr std::memory_order kRelaxed = std::memory_order_relaxed;

}  // namespace

ApiServer::ApiServer(ApiServerConfig config, CommandSink& sink, StateSource& state,
                     zmq::context_t* ctx)
    : config_(std::move(config)), handler_(config_.handler, sink, state), publisher_(state) {
  if (ctx == nullptr) {
    owned_ctx_ = std::make_unique<zmq::context_t>(1);
    ctx_ = owned_ctx_.get();
  } else {
    ctx_ = ctx;
  }
}

ApiServer::~ApiServer() {
  stop();
}

void ApiServer::start() {
  if (thread_.joinable()) throw std::logic_error("ApiServer::start: already started");
  wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (wake_fd_ < 0) throw std::system_error(errno, std::generic_category(), "eventfd");

  std::promise<void> started;
  auto bound = started.get_future();
  // The thread owns the promise, so set_value() never races with start() returning.
  thread_ = std::thread([this, p = std::move(started)]() mutable { run(p); });
  try {
    bound.get();
  } catch (...) {
    thread_.join();
    ::close(wake_fd_);
    wake_fd_ = -1;
    throw;
  }
}

void ApiServer::stop() {
  if (!thread_.joinable()) return;
  const std::uint64_t one = 1;
  // eventfd write of 8 bytes cannot be partial; it only fails if the counter would overflow.
  [[maybe_unused]] const auto n = ::write(wake_fd_, &one, sizeof one);
  thread_.join();
  ::close(wake_fd_);
  wake_fd_ = -1;
}

ApiServerStats ApiServer::stats() const noexcept {
  ApiServerStats s;
  s.handler = handler_.stats();
  s.published = publisher_.published();
  s.publish_ticks_missed = publisher_.ticks_folded();
  s.bad_envelopes = bad_envelopes_.load(kRelaxed);
  return s;
}

void ApiServer::run(std::promise<void>& started) noexcept {
  ::pthread_setname_np(::pthread_self(), "rcs_api");

  // Default-constructed sockets hold no handle and close nothing. (Not std::optional: GCC 13 -O3
  // reports a false -Wmaybe-uninitialized in optional<socket_t>'s destructor.)
  zmq::socket_t router;
  zmq::socket_t pub;
  Fd timer;

  // ---- setup: everything is created on this thread, which is the only one that uses it ----
  try {
    router = zmq::socket_t(*ctx_, zmq::socket_type::router);
    router.set(zmq::sockopt::linger, 0);
    router.set(zmq::sockopt::rcvhwm, config_.router_rcvhwm);
    router.set(zmq::sockopt::sndhwm, config_.router_sndhwm);
    // Oversized messages are refused by the transport (the peer is disconnected).
    router.set(zmq::sockopt::maxmsgsize, static_cast<std::int64_t>(DecodeLimits::kMaxMessageBytes));
    // A client that reconnects with the same routing id takes over the old connection, so its
    // retries keep the same idempotency key.
    router.set(zmq::sockopt::router_handover, true);
    router.bind(config_.router_endpoint);
    bound_router_ = router.get(zmq::sockopt::last_endpoint);

    if (!config_.pub_endpoint.empty()) {
      pub = zmq::socket_t(*ctx_, zmq::socket_type::pub);
      pub.set(zmq::sockopt::linger, 0);
      pub.set(zmq::sockopt::sndhwm, config_.pub_sndhwm);
      if (config_.pub_sndbuf_bytes > 0) pub.set(zmq::sockopt::sndbuf, config_.pub_sndbuf_bytes);
      pub.bind(config_.pub_endpoint);
      bound_pub_ = pub.get(zmq::sockopt::last_endpoint);

      if (config_.publish_rate_hz > 0.0) {
        timer.reset(::timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC));
        if (!timer.valid()) throw std::system_error(errno, std::generic_category(), "timerfd");
        const auto period_ns =
            std::max<long long>(1000, std::llround(1e9 / config_.publish_rate_hz));
        itimerspec its{};
        its.it_interval.tv_sec = static_cast<time_t>(period_ns / 1'000'000'000LL);
        its.it_interval.tv_nsec = static_cast<long>(period_ns % 1'000'000'000LL);
        its.it_value = its.it_interval;
        if (::timerfd_settime(timer.get(), 0, &its, nullptr) != 0) {
          throw std::system_error(errno, std::generic_category(), "timerfd_settime");
        }
      }
    }
    running_.store(true, std::memory_order_release);
    started.set_value();
  } catch (...) {
    started.set_exception(std::current_exception());
    return;  // the socket destructors close whatever was opened (linger 0)
  }

  // ---- loop ----
  Bytes reply;
  zmq_pollitem_t items[3] = {
      {router.handle(), 0, ZMQ_POLLIN, 0},
      {nullptr, wake_fd_, ZMQ_POLLIN, 0},
      {nullptr, timer.get(), ZMQ_POLLIN, 0},
  };
  const int nitems = timer.valid() ? 3 : 2;

  try {
    for (;;) {
      if (::zmq_poll(items, nitems, -1) < 0) {
        if (zmq_errno() == EINTR) continue;
        break;  // ETERM: context shut down underneath us
      }
      if ((items[1].revents & ZMQ_POLLIN) != 0) break;  // stop()

      if ((items[0].revents & ZMQ_POLLIN) != 0) {
        for (std::size_t n = 0; n < config_.max_batch; ++n) {
          zmq::message_t identity;
          if (!router.recv(identity, zmq::recv_flags::dontwait)) break;  // drained

          // Frames after the routing id: [payload] (DEALER) or ["", payload] (REQ / DEALER
          // emulating REQ). Anything else is answered with MALFORMED. All frames of a message
          // are already here (ZeroMQ delivers multipart messages atomically).
          std::array<zmq::message_t, 2> parts;
          std::size_t nparts = 0;
          bool extra = false;
          bool more = identity.more();
          while (more) {
            zmq::message_t frame;
            if (!router.recv(frame, zmq::recv_flags::none)) break;
            more = frame.more();
            if (nparts < parts.size()) {
              parts[nparts++] = std::move(frame);
            } else {
              extra = true;
            }
          }
          const bool delimited = nparts >= 1 && parts[0].size() == 0 && nparts == 2;
          const std::string_view who(static_cast<const char*>(identity.data()), identity.size());
          if (!extra && nparts == 1) {
            handler_.handle(who, view(parts[0]), reply);
          } else if (!extra && delimited) {
            handler_.handle(who, view(parts[1]), reply);
          } else {
            bad_envelopes_.fetch_add(1, kRelaxed);
            handler_.make_error_reply(
                ErrorCode::kMalformed,
                "expected frames [payload] or [\"\", payload] after the routing id", reply);
          }
          const bool echo_delim = nparts >= 1 && parts[0].size() == 0 && (nparts == 2 || extra);
          // ROUTER never blocks on send: an unknown or full peer just loses the reply.
          (void)router.send(identity, zmq::send_flags::sndmore | zmq::send_flags::dontwait);
          if (echo_delim) {
            (void)router.send(zmq::message_t{},
                              zmq::send_flags::sndmore | zmq::send_flags::dontwait);
          }
          (void)router.send(zmq::buffer(reply), zmq::send_flags::dontwait);
        }
      }

      if (nitems == 3 && (items[2].revents & ZMQ_POLLIN) != 0) {
        std::uint64_t expirations = 0;
        if (::read(timer.get(), &expirations, sizeof expirations) != sizeof expirations) {
          expirations = 1;  // readable but no count: treat it as one tick
        }
        // If we were late (e.g. a long request batch), the late ticks are folded into one
        // message with the latest state instead of a burst of identical ones. A snapshot whose
        // sequence has not advanced past the last published one is not sent at all.
        publisher_.on_timer(expirations, [&pub](ByteView msg) {
          // PUB never blocks: a subscriber whose queue is at its HWM silently misses this message.
          return pub.send(zmq::const_buffer(msg.data(), msg.size()), zmq::send_flags::dontwait)
              .has_value();
        });
      }
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "rcs_api: API thread stopped on error: %s\n", e.what());
  }
  running_.store(false, std::memory_order_release);
  // Sockets close here with linger 0: pending replies/state messages are dropped, never waited on.
}

}  // namespace rcs::api
