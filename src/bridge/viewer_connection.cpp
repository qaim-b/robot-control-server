#include "rcs/bridge/viewer_connection.hpp"

#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <utility>

namespace rcs::bridge {

ViewerConnection::ViewerConnection(int fd, ViewerId id, std::string peer,
                                   const ConnectionConfig& config, Clock::time_point now)
    : fd_(fd),
      id_(id),
      peer_(std::move(peer)),
      config_(config),
      decoder_(ws::Decoder::Role::kServer, ws::Decoder::Limits{config.max_message_bytes}),
      handshake_deadline_(now + config.handshake_timeout) {
  // Small messages (acks) must not wait for Nagle's algorithm.
  const int one = 1;
  (void)::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
  if (config_.sndbuf_bytes > 0) {
    (void)::setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &config_.sndbuf_bytes,
                       sizeof config_.sndbuf_bytes);
  }
}

ViewerConnection::~ViewerConnection() {
  if (fd_ >= 0) ::close(fd_);
}

Clock::time_point ViewerConnection::deadline() const noexcept {
  switch (state_) {
    case State::kHandshake:
      return handshake_deadline_;
    case State::kClosing:
      return close_deadline_;
    default:
      return Clock::time_point::max();
  }
}

void ViewerConnection::on_timer(Clock::time_point now) {
  if (state_ == State::kHandshake && now >= handshake_deadline_) {
    finish("no complete handshake within the timeout");
  } else if (state_ == State::kClosing && now >= close_deadline_) {
    finish(close_reason_.empty() ? "closing handshake timed out" : close_reason_);
  }
}

void ViewerConnection::finish(std::string reason) {
  if (state_ == State::kClosed) return;
  if (close_reason_.empty()) close_reason_ = std::move(reason);
  state_ = State::kClosed;
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void ViewerConnection::on_readable(Clock::time_point now, std::vector<Incoming>& out) {
  char buf[16 * 1024];
  for (int i = 0; i < 4 && state_ != State::kClosed; ++i) {
    const ssize_t n = ::recv(fd_, buf, sizeof buf, 0);
    if (n > 0) {
      consume(buf, static_cast<std::size_t>(n), now, out);
      if (static_cast<std::size_t>(n) < sizeof buf) break;
      continue;
    }
    if (n == 0) {
      finish(close_received_ || write_shut_ ? "closed" : "TCP connection closed without a Close");
      return;
    }
    if (errno == EINTR) continue;
    if (errno == EAGAIN) break;  // = EWOULDBLOCK on Linux
    finish("receive failed");
    return;
  }
}

void ViewerConnection::consume(const char* data, std::size_t n, Clock::time_point now,
                               std::vector<Incoming>& out) {
  if (write_shut_ || refused_) return;  // lingering close, or a refused handshake: discard
  if (state_ == State::kHandshake) {
    handshake_buf_.append(data, n);
    ws::HandshakeResult r = ws::process_handshake(handshake_buf_, config_.handshake);
    if (r.kind == ws::HandshakeResult::Kind::kIncomplete) return;
    origin_ = r.origin;
    queue_raw(r.response);
    if (r.kind == ws::HandshakeResult::Kind::kReject) {
      rejected_ = r.status;
      refused_ = true;
      close_reason_ = "handshake refused (" + std::to_string(r.status) + "): " + r.reason;
      state_ = State::kClosing;
      close_deadline_ = now + config_.close_timeout;
      shutdown_after_flush_ = true;
      handshake_buf_.clear();
      flush(now);
      return;
    }
    state_ = State::kOpen;
    opened_ = true;
    // Anything after the request head is already WebSocket data.
    const std::string rest = handshake_buf_.substr(r.consumed);
    handshake_buf_.clear();
    handshake_buf_.shrink_to_fit();
    flush(now);
    if (!rest.empty()) {
      decoder_.feed(rest);
      drain_frames(now, out);
    }
    return;
  }
  decoder_.feed(std::string_view(data, n));
  drain_frames(now, out);
}

void ViewerConnection::drain_frames(Clock::time_point now, std::vector<Incoming>& out) {
  using K = ws::Event::Kind;
  while (state_ == State::kOpen || (state_ == State::kClosing && !close_received_)) {
    auto ev = decoder_.next();
    if (!ev) return;
    switch (ev->kind) {
      case K::kText:
      case K::kBinary:
        // After our Close, data frames are still read but no longer acted on (7.1.4 ... 7.1.6).
        if (state_ == State::kOpen) {
          out.push_back(Incoming{id_, std::move(ev->payload), ev->kind == K::kBinary, now});
        }
        break;
      case K::kPing: {
        if (close_sent_) break;  // nothing may follow our Close (5.5.1)
        std::string frame;
        ws::encode_frame(ws::Opcode::kPong, ev->payload, frame);
        queue_raw(frame);
        flush(now);
        break;
      }
      case K::kPong:
        break;
      case K::kClose:
        close_received_ = true;
        if (!close_sent_) {
          // Echo the peer's status code (none if it sent none).
          send_close(ev->code == ws::close_code::kNoStatus ? 0 : ev->code, {}, now);
        }
        close_reason_ = "closed by the viewer (code " + std::to_string(ev->code) + ")";
        shutdown_after_flush_ = true;
        flush(now);
        return;
      case K::kError:
        close_received_ = true;  // nothing more will be read as frames
        close_reason_ = "protocol error: " + ev->payload;
        if (!close_sent_) send_close(ev->code, ev->payload, now);
        shutdown_after_flush_ = true;
        flush(now);
        return;
    }
  }
}

void ViewerConnection::queue_raw(std::string_view bytes) {
  out_.append(bytes);
}

void ViewerConnection::send_close(std::uint16_t code, std::string_view reason,
                                  Clock::time_point now) {
  std::string frame;
  ws::encode_frame(ws::Opcode::kClose, code == 0 ? std::string() : ws::close_payload(code, reason),
                   frame);
  queue_raw(frame);
  close_sent_ = true;
  state_ = State::kClosing;
  close_deadline_ = now + config_.close_timeout;
}

void ViewerConnection::close(std::uint16_t code, std::string_view reason, Clock::time_point now) {
  if (state_ == State::kOpen) {
    close_reason_ = "closed by the bridge: " + std::string(reason);
    send_close(code, reason, now);
    flush(now);
  } else if (state_ == State::kHandshake) {
    finish("closed by the bridge during the handshake");
  }
}

ViewerConnection::SendResult ViewerConnection::send_frame(std::string_view frame, MessageClass cls,
                                                          Clock::time_point now) {
  if (state_ != State::kOpen) return SendResult::kNotOpen;
  if (cls == MessageClass::kStream && backlog() > 0) return SendResult::kDropped;
  if (backlog() + frame.size() > config_.max_backlog_bytes) {
    slow_ = true;
    finish("disconnected: unsent backlog over " + std::to_string(config_.max_backlog_bytes) +
           " bytes (the viewer stopped reading)");
    return SendResult::kDisconnected;
  }
  out_.append(frame);
  flush(now);
  return SendResult::kQueued;
}

void ViewerConnection::on_writable(Clock::time_point now) {
  flush(now);
}

void ViewerConnection::flush(Clock::time_point now) {
  while (fd_ >= 0 && out_pos_ < out_.size()) {
    const ssize_t n =
        ::send(fd_, out_.data() + out_pos_, out_.size() - out_pos_, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n > 0) {
      out_pos_ += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && errno == EAGAIN) break;  // = EWOULDBLOCK on Linux
    finish("send failed");
    return;
  }
  if (out_pos_ == out_.size()) {
    out_.clear();
    out_pos_ = 0;
    if (shutdown_after_flush_ && !write_shut_ && fd_ >= 0) {
      // Lingering close: send FIN, then read until the peer closes (or close_timeout).
      ::shutdown(fd_, SHUT_WR);
      write_shut_ = true;
      close_deadline_ = std::min(close_deadline_, now + config_.close_timeout);
    }
  } else if (out_pos_ >= 64 * 1024) {
    out_.erase(0, out_pos_);
    out_pos_ = 0;
  }
}

}  // namespace rcs::bridge
