#include "rcs/bridge/bridge.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <random>
#include <stdexcept>
#include <zmq.hpp>

#include "rcs/common/log.hpp"

namespace rcs::bridge {

namespace {

std::string routing_id(const char* prefix) {
  std::random_device rd;
  const std::uint64_t v = (static_cast<std::uint64_t>(rd()) << 32) ^ rd();
  char hex[17];
  std::snprintf(hex, sizeof hex, "%016llx", static_cast<unsigned long long>(v));
  return std::string(prefix) + hex;
}

std::string peer_name(const sockaddr_storage& addr) {
  char host[INET6_ADDRSTRLEN] = "?";
  unsigned port = 0;
  if (addr.ss_family == AF_INET) {
    const auto* a = reinterpret_cast<const sockaddr_in*>(&addr);
    ::inet_ntop(AF_INET, &a->sin_addr, host, sizeof host);
    port = ntohs(a->sin_port);
  } else if (addr.ss_family == AF_INET6) {
    const auto* a = reinterpret_cast<const sockaddr_in6*>(&addr);
    ::inet_ntop(AF_INET6, &a->sin6_addr, host, sizeof host);
    port = ntohs(a->sin6_port);
  }
  return std::string(host) + ":" + std::to_string(port);
}

long timeout_ms(Clock::time_point now, Clock::time_point deadline) {
  if (deadline <= now) return 0;
  const auto ms = std::chrono::ceil<std::chrono::milliseconds>(deadline - now).count();
  return static_cast<long>(std::min<std::int64_t>(ms, 1000));
}

}  // namespace

Bridge::Bridge(BridgeConfig config, obs::MetricsRegistry& registry)
    : config_([&] {
        config.translator.api_endpoint = config.api_endpoint;
        return std::move(config);
      }()),
      metrics_(registry),
      translator_(config_.translator, *this, metrics_) {
  wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (wake_fd_ < 0) throw std::runtime_error("eventfd failed");
}

Bridge::~Bridge() {
  viewers_.clear();
  sub_.reset();
  commands_.reset();
  estop_.reset();
  ctx_.reset();
  if (listen_fd_ >= 0) ::close(listen_fd_);
  if (wake_fd_ >= 0) ::close(wake_fd_);
}

void Bridge::stop() noexcept {
  const std::uint64_t one = 1;
  [[maybe_unused]] const ssize_t n = ::write(wake_fd_, &one, sizeof one);
}

void Bridge::start() {
  // WebSocket listener.
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_PASSIVE | AI_NUMERICSERV;
  addrinfo* res = nullptr;
  const std::string port = std::to_string(config_.listen_port);
  const int gai = ::getaddrinfo(config_.listen_host.empty() ? nullptr : config_.listen_host.c_str(),
                                port.c_str(), &hints, &res);
  if (gai != 0) {
    throw std::runtime_error("cannot resolve " + config_.listen_host + ": " + ::gai_strerror(gai));
  }
  std::string err = "no address";
  for (addrinfo* a = res; a != nullptr; a = a->ai_next) {
    const int fd = ::socket(a->ai_family, a->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) continue;
    const int one = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (::bind(fd, a->ai_addr, a->ai_addrlen) == 0 && ::listen(fd, 64) == 0) {
      listen_fd_ = fd;
      break;
    }
    err = std::strerror(errno);
    ::close(fd);
  }
  ::freeaddrinfo(res);
  if (listen_fd_ < 0) {
    throw std::runtime_error("cannot listen on " + config_.listen_host + ":" + port + ": " + err);
  }
  sockaddr_storage bound{};
  socklen_t len = sizeof bound;
  ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&bound), &len);
  port_ = bound.ss_family == AF_INET6
              ? ntohs(reinterpret_cast<const sockaddr_in6*>(&bound)->sin6_port)
              : ntohs(reinterpret_cast<const sockaddr_in*>(&bound)->sin_port);

  // Controller side.
  ctx_ = std::make_unique<zmq::context_t>(1);
  sub_ = std::make_unique<zmq::socket_t>(*ctx_, zmq::socket_type::sub);
  sub_->set(zmq::sockopt::linger, 0);
  sub_->set(zmq::sockopt::rcvhwm, 1000);
  sub_->set(zmq::sockopt::subscribe, "");
  sub_->connect(config_.state_endpoint);
  auto dealer = [&](const char* prefix) {
    auto s = std::make_unique<zmq::socket_t>(*ctx_, zmq::socket_type::dealer);
    s->set(zmq::sockopt::routing_id, routing_id(prefix));
    s->set(zmq::sockopt::linger, 0);
    s->set(zmq::sockopt::immediate, true);  // refuse sends while not connected
    s->set(zmq::sockopt::sndhwm, 64);
    s->connect(config_.api_endpoint);
    return s;
  };
  commands_ = dealer("rcs-bridge-");
  estop_ = dealer("rcs-bridge-estop-");
}

bool Bridge::send_request(Channel channel, api::ByteView bytes) {
  zmq::socket_t& s = channel == Channel::kEStop ? *estop_ : *commands_;
  try {
    return s.send(zmq::buffer(bytes.data(), bytes.size()), zmq::send_flags::dontwait).has_value();
  } catch (const zmq::error_t& e) {
    log::warn("rcs_bridge: request send failed: %s", e.what());
    return false;
  }
}

void Bridge::count(ViewerConnection::SendResult r, MessageClass cls) {
  using R = ViewerConnection::SendResult;
  if (r == R::kQueued) {
    (cls == MessageClass::kStream ? metrics_.frames_sent_stream : metrics_.frames_sent_reliable)
        .inc();
  } else if (r == R::kDropped) {
    metrics_.frames_dropped.inc();
  } else if (r == R::kDisconnected) {
    metrics_.viewers_disconnected_slow.inc();
  }
}

void Bridge::send(ViewerId viewer, std::string_view text, MessageClass cls) {
  for (auto& v : viewers_) {
    if (v->id() != viewer) continue;
    frame_.clear();
    ws::encode_frame(ws::Opcode::kText, text, frame_);
    count(v->send_frame(frame_, cls, now_), cls);
    return;
  }
}

void Bridge::broadcast(std::string_view text, MessageClass cls) {
  frame_.clear();
  ws::encode_frame(ws::Opcode::kText, text, frame_);  // encoded once for every viewer
  for (auto& v : viewers_) {
    if (v->state() == ViewerConnection::State::kOpen) count(v->send_frame(frame_, cls, now_), cls);
  }
}

void Bridge::accept_viewers(Clock::time_point now) {
  for (int i = 0; i < 16; ++i) {
    sockaddr_storage addr{};
    socklen_t len = sizeof addr;
    const int fd = ::accept4(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len,
                             SOCK_NONBLOCK | SOCK_CLOEXEC);
    if (fd < 0) {
      if (errno == EINTR) continue;
      if (errno != EAGAIN) log::warn("rcs_bridge: accept: %s", std::strerror(errno));
      return;
    }
    const std::string peer = peer_name(addr);
    if (viewers_.size() >= config_.max_viewers) {
      static constexpr std::string_view kBusy =
          "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
      (void)::send(fd, kBusy.data(), kBusy.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
      ::close(fd);
      metrics_.handshakes_rejected.inc();
      log::warn("rcs_bridge: refused %s: %zu connections already (max_viewers)", peer.c_str(),
                viewers_.size());
      continue;
    }
    viewers_.push_back(
        std::make_unique<ViewerConnection>(fd, next_viewer_++, peer, config_.connection, now));
  }
}

void Bridge::read_viewers(const std::vector<std::size_t>& readable, Clock::time_point now) {
  batch_.clear();
  for (std::size_t i : readable) {
    ViewerConnection& v = *viewers_[i];
    v.on_readable(now, batch_);
    if (v.take_opened()) {
      metrics_.connections.inc();
      log::info("rcs_bridge: viewer %llu connected from %s (origin %s)",
                static_cast<unsigned long long>(v.id()), v.peer().c_str(),
                v.origin().empty() ? "none" : v.origin().c_str());
      translator_.viewer_opened(v.id(), now);
    }
    if (v.take_rejected()) {
      metrics_.handshakes_rejected.inc();
      log::warn("rcs_bridge: %s: %s", v.peer().c_str(), v.close_reason().c_str());
    }
  }
  if (!batch_.empty()) translator_.on_viewer_messages(batch_, now);
}

void Bridge::drain_replies(zmq::socket_t& socket, Channel channel, Clock::time_point now) {
  for (int i = 0; i < 1000; ++i) {
    zmq::message_t msg;
    if (!socket.recv(msg, zmq::recv_flags::dontwait)) return;
    for (bool more = msg.more(); more;) {  // a reply is one frame; drop anything else
      zmq::message_t extra;
      if (!socket.recv(extra, zmq::recv_flags::dontwait)) break;
      more = extra.more();
    }
    translator_.on_reply(channel, {static_cast<const std::uint8_t*>(msg.data()), msg.size()}, now);
  }
}

void Bridge::drain_states(Clock::time_point now) {
  for (int i = 0; i < 1000; ++i) {
    zmq::message_t msg;
    if (!sub_->recv(msg, zmq::recv_flags::dontwait)) return;
    auto d = api::decode_state({static_cast<const std::uint8_t*>(msg.data()), msg.size()});
    if (d) translator_.on_state(*d.value, now);
  }
}

void Bridge::reap() {
  for (auto it = viewers_.begin(); it != viewers_.end();) {
    ViewerConnection& v = **it;
    if (v.state() != ViewerConnection::State::kClosed) {
      ++it;
      continue;
    }
    translator_.viewer_closed(v.id());
    log::info("rcs_bridge: viewer %llu (%s) gone: %s", static_cast<unsigned long long>(v.id()),
              v.peer().c_str(), v.close_reason().c_str());
    it = viewers_.erase(it);
  }
  const auto open = std::count_if(viewers_.begin(), viewers_.end(), [](const auto& v) {
    return v->state() == ViewerConnection::State::kOpen;
  });
  metrics_.viewers.set(static_cast<double>(open));
}

void Bridge::run(int stop_fd) {
  if (!sub_) throw std::logic_error("Bridge::run before start()");
  std::vector<zmq_pollitem_t> items;
  std::vector<std::size_t> readable;
  constexpr std::size_t kFixed = 6;  // wake, stop_fd, listen, sub, commands, estop
  bool stopping = false;
  while (!stopping) {
    now_ = Clock::now();
    Clock::time_point deadline = translator_.next_deadline();
    for (const auto& v : viewers_) deadline = std::min(deadline, v->deadline());

    items.clear();
    items.push_back({nullptr, wake_fd_, ZMQ_POLLIN, 0});
    items.push_back({nullptr, stop_fd, static_cast<short>(stop_fd >= 0 ? ZMQ_POLLIN : 0), 0});
    items.push_back({nullptr, listen_fd_, ZMQ_POLLIN, 0});
    items.push_back({sub_->handle(), 0, ZMQ_POLLIN, 0});
    items.push_back({commands_->handle(), 0, ZMQ_POLLIN, 0});
    items.push_back({estop_->handle(), 0, ZMQ_POLLIN, 0});
    for (const auto& v : viewers_) {
      short ev = ZMQ_POLLIN;
      if (v->wants_write()) ev = static_cast<short>(ev | ZMQ_POLLOUT);
      items.push_back({nullptr, v->fd(), ev, 0});
    }
    if (stop_fd < 0) items[1].fd = wake_fd_;  // keep the index layout; polls the eventfd twice

    const int rc =
        ::zmq_poll(items.data(), static_cast<int>(items.size()), timeout_ms(now_, deadline));
    if (rc < 0 && zmq_errno() != EINTR) {
      log::error("rcs_bridge: zmq_poll: %s", zmq_strerror(zmq_errno()));
      break;
    }
    now_ = Clock::now();
    const auto in = [&](std::size_t i) { return (items[i].revents & ZMQ_POLLIN) != 0; };
    if (in(0) || (stop_fd >= 0 && in(1))) stopping = true;

    // 1. Viewer input first: an emergency stop must not wait for anything else in this pass.
    readable.clear();
    for (std::size_t i = 0; i < viewers_.size(); ++i) {
      if ((items[kFixed + i].revents & (ZMQ_POLLIN | ZMQ_POLLERR)) != 0) readable.push_back(i);
    }
    if (!readable.empty()) read_viewers(readable, now_);
    // 2. Controller replies (the EStop socket first), 3. controller state.
    if (in(5)) drain_replies(*estop_, Channel::kEStop, now_);
    if (in(4)) drain_replies(*commands_, Channel::kCommands, now_);
    if (in(3)) drain_states(now_);
    // 4. New connections.
    if (in(2)) accept_viewers(now_);
    // 5. Output that the kernel would not take before.
    for (std::size_t i = 0; i < items.size() - kFixed && i < viewers_.size(); ++i) {
      if ((items[kFixed + i].revents & ZMQ_POLLOUT) != 0) viewers_[i]->on_writable(now_);
    }
    // 6. Timers.
    translator_.on_tick(now_);
    for (auto& v : viewers_) v->on_timer(now_);
    reap();
  }
  shutdown_viewers();
}

void Bridge::shutdown_viewers() {
  now_ = Clock::now();
  for (auto& v : viewers_)
    v->close(ws::close_code::kGoingAway, "rcs_bridge is shutting down", now_);
  const auto until = now_ + std::chrono::seconds(1);
  std::vector<zmq_pollitem_t> items;
  while (!viewers_.empty() && Clock::now() < until) {
    items.clear();
    for (const auto& v : viewers_) {
      short ev = ZMQ_POLLIN;
      if (v->wants_write()) ev = static_cast<short>(ev | ZMQ_POLLOUT);
      items.push_back({nullptr, v->fd(), ev, 0});
    }
    (void)::zmq_poll(items.data(), static_cast<int>(items.size()), 50);
    now_ = Clock::now();
    std::vector<Incoming> ignored;
    for (std::size_t i = 0; i < items.size() && i < viewers_.size(); ++i) {
      if ((items[i].revents & (ZMQ_POLLIN | ZMQ_POLLERR)) != 0)
        viewers_[i]->on_readable(now_, ignored);
      if ((items[i].revents & ZMQ_POLLOUT) != 0) viewers_[i]->on_writable(now_);
      viewers_[i]->on_timer(now_);
    }
    reap();
  }
  viewers_.clear();
  metrics_.viewers.set(0.0);
}

}  // namespace rcs::bridge
