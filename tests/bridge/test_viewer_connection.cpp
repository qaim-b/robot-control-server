// ViewerConnection over a real socket pair: the bridge's end is non-blocking, as in the event
// loop; the test plays the browser on the other end.
#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <memory>
#include <string>
#include <vector>

#include "rcs/bridge/viewer_connection.hpp"
#include "rcs/bridge/ws_frame.hpp"

namespace {

using namespace rcs::bridge;
using namespace std::chrono_literals;

constexpr const char* kUpgrade =
    "GET /live HTTP/1.1\r\n"
    "Host: localhost:8765\r\n"
    "Upgrade: websocket\r\n"
    "Connection: Upgrade\r\n"
    "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
    "Sec-WebSocket-Version: 13\r\n"
    "Origin: http://localhost:5173\r\n"
    "\r\n";

class ViewerConnectionTest : public ::testing::Test {
 protected:
  void SetUp() override {
    int sv[2];
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, sv), 0);
    ASSERT_EQ(::fcntl(sv[0], F_SETFL, ::fcntl(sv[0], F_GETFL) | O_NONBLOCK), 0);
    client_ = sv[1];
    conn_ = std::make_unique<ViewerConnection>(sv[0], 1, "test", config_, now_);
  }
  void TearDown() override {
    conn_.reset();
    if (client_ >= 0) ::close(client_);
  }

  void client_write(std::string_view bytes) {
    ASSERT_EQ(::write(client_, bytes.data(), bytes.size()), static_cast<ssize_t>(bytes.size()));
  }
  void client_send(ws::Opcode op, std::string_view payload) {
    std::string f;
    const ws::Mask mask{0x12, 0x34, 0x56, 0x78};
    ws::encode_frame(op, payload, f, &mask);
    client_write(f);
  }
  // Everything the bridge has written so far (waits up to 1 s for the first byte). "" on EOF.
  std::string client_read(int timeout_ms = 1000) {
    std::string got;
    pollfd p{client_, POLLIN, 0};
    while (::poll(&p, 1, got.empty() ? timeout_ms : 0) > 0) {
      char buf[65536];
      const ssize_t n = ::read(client_, buf, sizeof buf);
      if (n <= 0) {
        eof_ = true;
        break;
      }
      got.append(buf, static_cast<std::size_t>(n));
    }
    return got;
  }
  std::vector<Incoming> pump() {
    std::vector<Incoming> in;
    conn_->on_readable(now_, in);
    return in;
  }
  void open() {
    client_write(kUpgrade);
    EXPECT_TRUE(pump().empty());
    ASSERT_EQ(conn_->state(), ViewerConnection::State::kOpen);
    EXPECT_TRUE(conn_->take_opened());
    const std::string r = client_read();
    ASSERT_EQ(r.rfind("HTTP/1.1 101 Switching Protocols\r\n", 0), 0U) << r;
    ASSERT_NE(r.find("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n"), std::string::npos);
  }
  // Server frames the client has received.
  std::vector<ws::Event> client_frames(std::string_view bytes) {
    client_dec_.feed(bytes);
    std::vector<ws::Event> ev;
    while (auto e = client_dec_.next()) ev.push_back(std::move(*e));
    return ev;
  }

  ConnectionConfig config_;
  Clock::time_point now_ = Clock::time_point{} + 1000s;
  std::unique_ptr<ViewerConnection> conn_;
  int client_ = -1;
  bool eof_ = false;
  ws::Decoder client_dec_{ws::Decoder::Role::kClient};
};

TEST_F(ViewerConnectionTest, HandshakeTextAndReply) {
  open();
  EXPECT_EQ(conn_->origin(), "http://localhost:5173");
  client_send(ws::Opcode::kText, R"({"type":"command"})");
  auto in = pump();
  ASSERT_EQ(in.size(), 1U);
  EXPECT_EQ(in[0].viewer, 1U);
  EXPECT_EQ(in[0].text, R"({"type":"command"})");
  EXPECT_FALSE(in[0].binary);

  std::string frame;
  ws::encode_frame(ws::Opcode::kText, "hello", frame);
  EXPECT_EQ(conn_->send_frame(frame, MessageClass::kReliable, now_),
            ViewerConnection::SendResult::kQueued);
  const auto ev = client_frames(client_read());
  ASSERT_EQ(ev.size(), 1U);
  EXPECT_EQ(ev[0].kind, ws::Event::Kind::kText);
  EXPECT_EQ(ev[0].payload, "hello");
}

TEST_F(ViewerConnectionTest, FramesPipelinedBehindTheRequestAreNotLost) {
  std::string f;
  const ws::Mask mask{1, 2, 3, 4};
  ws::encode_frame(ws::Opcode::kText, "first", f, &mask);
  client_write(std::string(kUpgrade) + f);
  auto in = pump();
  ASSERT_EQ(in.size(), 1U);
  EXPECT_EQ(in[0].text, "first");
}

TEST_F(ViewerConnectionTest, PingGetsPong) {
  open();
  client_send(ws::Opcode::kPing, "abc");
  EXPECT_TRUE(pump().empty());
  const auto ev = client_frames(client_read());
  ASSERT_EQ(ev.size(), 1U);
  EXPECT_EQ(ev[0].kind, ws::Event::Kind::kPong);
  EXPECT_EQ(ev[0].payload, "abc");
}

TEST_F(ViewerConnectionTest, ViewerCloseIsEchoedThenFin) {
  open();
  client_send(ws::Opcode::kClose, ws::close_payload(1000, "bye"));
  pump();
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosing);
  const auto ev = client_frames(client_read());
  ASSERT_EQ(ev.size(), 1U);
  EXPECT_EQ(ev[0].kind, ws::Event::Kind::kClose);
  EXPECT_EQ(ev[0].code, 1000);
  client_read(200);
  EXPECT_TRUE(eof_);  // the bridge half-closed
  ::close(client_);
  client_ = -1;
  pump();
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosed);
  EXPECT_NE(conn_->close_reason().find("1000"), std::string::npos);
}

TEST_F(ViewerConnectionTest, BridgeCloseSendsGoingAway) {
  open();
  conn_->close(ws::close_code::kGoingAway, "shutting down", now_);
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosing);
  // Stream and reliable frames are refused once closing.
  EXPECT_EQ(conn_->send_frame("x", MessageClass::kReliable, now_),
            ViewerConnection::SendResult::kNotOpen);
  const auto ev = client_frames(client_read());
  ASSERT_EQ(ev.size(), 1U);
  EXPECT_EQ(ev[0].code, ws::close_code::kGoingAway);
  EXPECT_EQ(ev[0].payload, "shutting down");
  client_send(ws::Opcode::kClose, ws::close_payload(1001, ""));
  pump();
  ::close(client_);
  client_ = -1;
  pump();
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosed);
}

TEST_F(ViewerConnectionTest, ProtocolErrorClosesWith1002) {
  open();
  std::string f;
  ws::encode_frame(ws::Opcode::kText, "unmasked", f);  // clients must mask
  client_write(f);
  EXPECT_TRUE(pump().empty());
  const auto ev = client_frames(client_read());
  ASSERT_EQ(ev.size(), 1U);
  EXPECT_EQ(ev[0].kind, ws::Event::Kind::kClose);
  EXPECT_EQ(ev[0].code, ws::close_code::kProtocolError);
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosing);
  // No close from the peer: the close timeout ends it.
  conn_->on_timer(now_ + 2s);
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosed);
}

TEST_F(ViewerConnectionTest, OversizeMessageClosesWith1009) {
  open();
  client_send(ws::Opcode::kText, std::string(config_.max_message_bytes + 1, 'a'));
  EXPECT_TRUE(pump().empty());
  const auto ev = client_frames(client_read());
  ASSERT_EQ(ev.size(), 1U);
  EXPECT_EQ(ev[0].code, ws::close_code::kMessageTooBig);
}

TEST_F(ViewerConnectionTest, RefusedHandshakeAnswersHttpAndCloses) {
  client_write("GET / HTTP/1.1\r\nHost: x\r\n\r\n");
  pump();
  EXPECT_EQ(conn_->take_rejected(), 426);
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosing);
  const std::string r = client_read();
  EXPECT_EQ(r.rfind("HTTP/1.1 426 ", 0), 0U) << r;
  client_read(200);
  EXPECT_TRUE(eof_);
}

TEST_F(ViewerConnectionTest, ForbiddenOriginIs403) {
  std::string req = kUpgrade;
  req.replace(req.find("http://localhost:5173"), 21, "https://evil.example");
  client_write(req);
  pump();
  EXPECT_EQ(conn_->take_rejected(), 403);
}

TEST_F(ViewerConnectionTest, HandshakeTimeout) {
  client_write("GET / HTTP/1.1\r\n");  // and nothing more
  pump();
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kHandshake);
  conn_->on_timer(now_ + 4s);
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kHandshake);
  conn_->on_timer(now_ + 5s);
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosed);
}

TEST_F(ViewerConnectionTest, SlowViewerDropsStreamFramesThenIsDisconnected) {
  config_.max_backlog_bytes = 256 * 1024;
  config_.sndbuf_bytes = 16 * 1024;
  int sv[2];
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, sv), 0);
  ASSERT_EQ(::fcntl(sv[0], F_SETFL, ::fcntl(sv[0], F_GETFL) | O_NONBLOCK), 0);
  ::close(client_);
  client_ = sv[1];
  conn_ = std::make_unique<ViewerConnection>(sv[0], 2, "slow", config_, now_);
  open();

  std::string frame;
  ws::encode_frame(ws::Opcode::kText, std::string(4000, 's'), frame);
  // The viewer does not read. Stream frames go out until the socket is full...
  int queued = 0;
  while (conn_->backlog() == 0 && queued < 100000) {
    ASSERT_EQ(conn_->send_frame(frame, MessageClass::kStream, now_),
              ViewerConnection::SendResult::kQueued);
    ++queued;
  }
  ASSERT_GT(conn_->backlog(), 0U);
  // ...then they are skipped, and the backlog does not grow.
  const std::size_t backlog = conn_->backlog();
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(conn_->send_frame(frame, MessageClass::kStream, now_),
              ViewerConnection::SendResult::kDropped);
  }
  EXPECT_EQ(conn_->backlog(), backlog);
  // Reliable frames still queue, up to the cap; then the viewer is cut off.
  ViewerConnection::SendResult r = ViewerConnection::SendResult::kQueued;
  int reliable = 0;
  while (r == ViewerConnection::SendResult::kQueued && reliable < 1000) {
    r = conn_->send_frame(frame, MessageClass::kReliable, now_);
    ++reliable;
  }
  EXPECT_EQ(r, ViewerConnection::SendResult::kDisconnected);
  EXPECT_TRUE(conn_->disconnected_slow());
  EXPECT_EQ(conn_->state(), ViewerConnection::State::kClosed);
  EXPECT_GE(reliable, static_cast<int>(config_.max_backlog_bytes / frame.size()) - 1);
}

TEST_F(ViewerConnectionTest, BacklogDrainsOnWritable) {
  config_.sndbuf_bytes = 16 * 1024;
  int sv[2];
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, sv), 0);
  ASSERT_EQ(::fcntl(sv[0], F_SETFL, ::fcntl(sv[0], F_GETFL) | O_NONBLOCK), 0);
  ::close(client_);
  client_ = sv[1];
  conn_ = std::make_unique<ViewerConnection>(sv[0], 3, "drain", config_, now_);
  open();
  std::string frame;
  ws::encode_frame(ws::Opcode::kText, std::string(4000, 'r'), frame);
  std::size_t sent = 0;
  for (int i = 0; i < 64; ++i) {
    ASSERT_EQ(conn_->send_frame(frame, MessageClass::kReliable, now_),
              ViewerConnection::SendResult::kQueued);
    sent += frame.size();
  }
  ASSERT_TRUE(conn_->wants_write());
  std::size_t received = 0;
  std::size_t frames = 0;
  for (int i = 0; i < 1000 && received < sent; ++i) {
    const std::string got = client_read(100);
    received += got.size();
    frames += client_frames(got).size();
    conn_->on_writable(now_);
  }
  EXPECT_EQ(received, sent);
  EXPECT_EQ(frames, 64U);
  EXPECT_FALSE(conn_->wants_write());
}

}  // namespace
