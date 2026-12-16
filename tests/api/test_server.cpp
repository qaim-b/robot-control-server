// In-process integration tests: a real ApiServer (ROUTER + PUB on its own thread) with fake
// backends, driven over inproc:// and tcp://127.0.0.1 by the C++ client and raw sockets.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <zmq.hpp>
#include <zmq_addon.hpp>

#include "fakes.hpp"
#include "rcs/api/client.hpp"
#include "rcs/api/server.hpp"

namespace rcs::api {
namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// Sink whose submit() takes a while: simulates a reply that arrives after the client timed out.
class SlowSink : public test::FakeSink {
 public:
  std::atomic<int> delay_ms{0};
  SubmitResult submit(const MotionCommand& cmd) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms.load()));
    return FakeSink::submit(cmd);
  }
};

class Server : public ::testing::TestWithParam<const char*> {
 protected:
  void SetUp() override {
    const std::string transport = GetParam();
    ApiServerConfig cfg;
    if (transport == "inproc") {
      cfg.router_endpoint = "inproc://rcs-api-router";
      cfg.pub_endpoint = "inproc://rcs-api-pub";
    } else {
      cfg.router_endpoint = "tcp://127.0.0.1:*";
      cfg.pub_endpoint = "tcp://127.0.0.1:*";
    }
    cfg.publish_rate_hz = 250.0;
    server = std::make_unique<ApiServer>(cfg, sink, state, &ctx);
    server->start();
  }
  void TearDown() override { server->stop(); }

  Client client(Client::Options opt = {std::chrono::milliseconds{2000}, 1, {}}) {
    return Client(ctx, server->router_endpoint(), opt);
  }

  zmq::socket_t raw_dealer() {
    zmq::socket_t s(ctx, zmq::socket_type::dealer);
    s.set(zmq::sockopt::linger, 0);
    s.set(zmq::sockopt::rcvtimeo, 2000);
    s.connect(server->router_endpoint());
    return s;
  }

  static Reply recv_reply(zmq::socket_t& s) {
    zmq::message_t m;
    EXPECT_TRUE(s.recv(m));
    auto d = decode_reply(ByteView(static_cast<const std::uint8_t*>(m.data()), m.size()));
    EXPECT_TRUE(d) << d.error.message;
    return d ? *d.value : Reply{};
  }

  zmq::context_t ctx;
  SlowSink sink;
  test::FakeState state;
  std::unique_ptr<ApiServer> server;
};

INSTANTIATE_TEST_SUITE_P(Transports, Server, ::testing::Values("inproc", "tcp"));

TEST_P(Server, PingGetStateAndMotionOverTheWire) {
  auto c = client();
  const Reply pong = c.call(Ping{});
  EXPECT_EQ(pong.code, ErrorCode::kOk);
  EXPECT_TRUE(std::holds_alternative<Pong>(pong.result));

  const Reply st = c.call(GetState{});
  ASSERT_TRUE(std::holds_alternative<RobotStateSnapshot>(st.result));
  EXPECT_EQ(std::get<RobotStateSnapshot>(st.result).mode, RobotMode::kMoving);

  const Reply mv = c.call(test::valid_movej());
  EXPECT_EQ(mv.code, ErrorCode::kOk) << mv.message;
  EXPECT_EQ(std::get<JobAccepted>(mv.result).job_id, 100U);
  EXPECT_EQ(sink.submits, 1);
}

TEST_P(Server, ProtocolErrorsComeBackAsCodesAndTheServerCarriesOn) {
  auto c = client();
  const Bytes unknown = test::request_header(3, 77, "Teleport").bytes();
  EXPECT_EQ(c.call_raw(unknown, 77).code, ErrorCode::kUnknownCommand);
  const Bytes future = test::request_header(3, 78, "Ping", 99).bytes();
  EXPECT_EQ(c.call_raw(future, 78).code, ErrorCode::kBadSchemaVersion);
  const Bytes junk = {0x93, 0xc1, 0xff};  // array header then garbage
  const Reply bad = c.call_raw(junk, std::nullopt);
  EXPECT_EQ(bad.code, ErrorCode::kMalformed);
  EXPECT_FALSE(bad.id.has_value());
  EXPECT_EQ(c.call(Ping{}).code, ErrorCode::kOk);
}

TEST_P(Server, DuplicateDeliveryIsExecutedOnce) {
  auto s = raw_dealer();
  const Bytes req = test::encode(5, test::valid_movej());
  s.send(zmq::buffer(req), zmq::send_flags::none);
  s.send(zmq::buffer(req), zmq::send_flags::none);
  const Reply a = recv_reply(s);
  const Reply b = recv_reply(s);
  EXPECT_EQ(a, b);
  EXPECT_EQ(a.code, ErrorCode::kOk);
  EXPECT_EQ(sink.submits, 1);
  EXPECT_EQ(server->stats().handler.cache_hits, 1U);
}

TEST_P(Server, ClientRetryAfterALateReplyIsNotExecutedTwice) {
  sink.delay_ms = 300;  // first reply arrives after the client's 100 ms timeout
  auto c = client({std::chrono::milliseconds{100}, 10, {}});
  const Reply r = c.call(PickPlace{3});
  EXPECT_EQ(r.code, ErrorCode::kOk);
  EXPECT_GE(c.attempts_sent(), 2U);  // it did retry, with the same id
  sink.delay_ms = 0;
  EXPECT_EQ(c.call(Ping{}).code, ErrorCode::kOk);  // flushes the duplicates through the server
  EXPECT_EQ(sink.submits, 1);
  EXPECT_GE(server->stats().handler.cache_hits, 1U);
}

TEST_P(Server, ReconnectingClientWithSameRoutingIdKeepsItsIdempotencyKey) {
  Reply first;
  {
    auto c1 = client({std::chrono::milliseconds{2000}, 1, "operator-panel-1"});
    first = c1.call(7, PickPlace{1});
  }
  auto c2 = client({std::chrono::milliseconds{2000}, 1, "operator-panel-1"});
  const Reply again = c2.call(7, PickPlace{1});
  EXPECT_EQ(again, first);
  EXPECT_EQ(sink.submits, 1);
}

TEST_P(Server, ReqSocketsWithAnEmptyDelimiterWorkToo) {
  zmq::socket_t req(ctx, zmq::socket_type::req);
  req.set(zmq::sockopt::linger, 0);
  req.set(zmq::sockopt::rcvtimeo, 2000);
  req.connect(server->router_endpoint());
  const Bytes ping = test::encode(1, Ping{});
  req.send(zmq::buffer(ping), zmq::send_flags::none);
  const Reply r = recv_reply(req);
  EXPECT_EQ(r.code, ErrorCode::kOk);
  EXPECT_EQ(r.id, 1U);
}

TEST_P(Server, UnexpectedFrameLayoutIsAnsweredWithMalformed) {
  auto s = raw_dealer();
  std::vector<zmq::const_buffer> frames = {zmq::str_buffer("a"), zmq::str_buffer("b"),
                                           zmq::str_buffer("c")};
  ASSERT_TRUE(zmq::send_multipart(s, frames));
  const Reply r = recv_reply(s);
  EXPECT_EQ(r.code, ErrorCode::kMalformed);
  EXPECT_EQ(server->stats().bad_envelopes, 1U);
  EXPECT_EQ(client().call(Ping{}).code, ErrorCode::kOk);
}

TEST_P(Server, BusyIsReturnedImmediatelyAndNotCached) {
  sink.busy = true;
  auto c = client();
  std::vector<double> ms;
  for (int i = 0; i < 200; ++i) {
    const auto t0 = Clock::now();
    const Reply r = c.call(test::valid_movej());
    ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
    ASSERT_EQ(r.code, ErrorCode::kBusy);
  }
  std::sort(ms.begin(), ms.end());
  std::printf("BUSY round trip: p50 %.3f ms, max %.3f ms\n", ms[ms.size() / 2], ms.back());
  EXPECT_LT(ms.back(), 250.0);  // generous for sanitizers; a blocking server would time out
  EXPECT_EQ(server->stats().handler.replies(ErrorCode::kBusy), 200U);
  EXPECT_EQ(server->stats().handler.cache_hits, 0U);
  sink.busy = false;
  EXPECT_EQ(c.call(test::valid_movej()).code, ErrorCode::kOk);
}

TEST_P(Server, StateIsPublishedAtTheConfiguredRate) {
  StateSubscriber sub(ctx, server->pub_endpoint(), /*conflate=*/false);
  ASSERT_TRUE(sub.receive(2000ms).has_value());  // connected and flowing
  const ApiServerStats s0 = server->stats();
  const auto t0 = Clock::now();
  std::uint64_t last_seq = 0;
  int received = 0;
  while (Clock::now() - t0 < 1s) {
    if (auto s = sub.receive(100ms)) {
      EXPECT_GT(s->sequence, last_seq);
      last_seq = s->sequence;
      ++received;
    }
  }
  const double secs = std::chrono::duration<double>(Clock::now() - t0).count();
  const ApiServerStats s1 = server->stats();
  const auto published = s1.published - s0.published;
  const auto folded = s1.publish_ticks_missed - s0.publish_ticks_missed;
  const double rate = static_cast<double>(published) / secs;
  const double tick_rate = static_cast<double>(published + folded) / secs;
  std::printf(
      "published %.1f msg/s (timer %.1f ticks/s, %llu late ticks folded), subscriber "
      "received %d in %.2f s\n",
      rate, tick_rate, static_cast<unsigned long long>(folded), received, secs);
  // The kernel timer keeps the period whatever the thread does ...
  EXPECT_NEAR(tick_rate, 250.0, 25.0);
  // ... and a thread that wakes up late publishes once and counts the ticks it folded (by design:
  // one fresh sample, not a burst of stale ones). At full speed that is rare. Under TSan on a
  // busy VM the API thread runs ~10x slower and folds noticeably more (seen: 207 msg/s).
  EXPECT_GT(rate, RCS_SANITIZED ? 150.0 : 225.0);
  // The test thread's own decoding lags under TSan (seen: 140 of 223 read within the window).
  EXPECT_GT(received, RCS_SANITIZED ? 50 : 200);
  EXPECT_EQ(sub.decode_errors(), 0U);
}

TEST_P(Server, StopIsPromptEvenWithClientsConnectedAndTraffic) {
  auto s = raw_dealer();
  const Bytes ping = test::encode(1, Ping{});
  for (int i = 0; i < 1000; ++i) s.send(zmq::buffer(ping), zmq::send_flags::dontwait);
  const auto t0 = Clock::now();
  server->stop();
  const auto ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  EXPECT_LT(ms, 500.0);
  EXPECT_FALSE(server->running());
}

// A source that never produces a new sample, like a seqlock read again within one control cycle.
// It signals when it has been read `wanted` times, so the test waits on a condition, not a clock.
class FrozenState : public StateSource {
 public:
  explicit FrozenState(std::uint64_t wanted) : wanted_(wanted) {}
  RobotStateSnapshot snapshot() const override {
    RobotStateSnapshot s;
    s.sequence = 7;
    std::lock_guard lock(mu_);
    if (++calls_ == wanted_) read_enough_.notify_all();
    return s;
  }
  bool wait_until_read_enough() const {
    std::unique_lock lock(mu_);
    // Hang guard only: at 1 kHz this takes a few ms.
    return read_enough_.wait_for(lock, 30s, [&] { return calls_ >= wanted_; });
  }
  std::uint64_t calls() const {
    std::lock_guard lock(mu_);
    return calls_;
  }

 private:
  const std::uint64_t wanted_;
  mutable std::mutex mu_;
  mutable std::condition_variable read_enough_;
  mutable std::uint64_t calls_ = 0;
};

TEST(ServerStateStream, ASequenceThatDoesNotAdvanceIsPublishedOnce) {
  zmq::context_t ctx;
  test::FakeSink sink;
  FrozenState state(5);
  ApiServerConfig cfg;
  cfg.router_endpoint = "inproc://frozen-router";
  cfg.pub_endpoint = "inproc://frozen-pub";
  cfg.publish_rate_hz = 1000.0;
  ApiServer server(cfg, sink, state, &ctx);
  server.start();
  ASSERT_TRUE(state.wait_until_read_enough());
  server.stop();  // joins the API thread: every tick it handled is accounted for
  const ApiServerStats s = server.stats();
  const std::uint64_t reads = state.calls();
  EXPECT_GE(reads, 5U);
  EXPECT_EQ(s.published, 1U);  // the first read; every later one had the same sequence
  // Each later read folded its tick (plus any late ticks, hence >=).
  EXPECT_GE(s.publish_ticks_missed, reads - 1);
}

TEST(ServerLifecycle, RepeatedStartStopNeverHangs) {
  zmq::context_t ctx;
  test::FakeSink sink;
  test::FakeState state;
  ApiServerConfig cfg;
  cfg.router_endpoint = "tcp://127.0.0.1:*";
  cfg.pub_endpoint = "tcp://127.0.0.1:*";
  for (int i = 0; i < 20; ++i) {
    ApiServer server(cfg, sink, state, &ctx);
    server.start();
    Client c(ctx, server.router_endpoint(), {std::chrono::milliseconds{2000}, 1, {}});
    ASSERT_EQ(c.call(Ping{}).code, ErrorCode::kOk);
    const auto t0 = Clock::now();
    server.stop();
    EXPECT_LT(Clock::now() - t0, 500ms);
  }
}

TEST(ServerLifecycle, OwnContextAndDestructorStop) {
  test::FakeSink sink;
  test::FakeState state;
  ApiServerConfig cfg;
  cfg.router_endpoint = "tcp://127.0.0.1:*";
  cfg.pub_endpoint = "";  // no state stream
  auto server = std::make_unique<ApiServer>(cfg, sink, state);
  server->start();
  EXPECT_TRUE(server->running());
  EXPECT_TRUE(server->pub_endpoint().empty());
  server.reset();  // destructor stops and joins, then the owned context terminates
}

TEST(ServerLifecycle, BindFailureIsReportedFromStart) {
  zmq::context_t ctx;
  test::FakeSink sink;
  test::FakeState state;
  ApiServerConfig cfg;
  cfg.router_endpoint = "tcp://127.0.0.1:*";
  cfg.pub_endpoint = "tcp://127.0.0.1:*";
  ApiServer first(cfg, sink, state, &ctx);
  first.start();
  ApiServerConfig clash = cfg;
  clash.router_endpoint = first.router_endpoint();  // port already in use
  ApiServer second(clash, sink, state, &ctx);
  EXPECT_ANY_THROW(second.start());
  EXPECT_FALSE(second.running());
  ApiServerConfig nonsense = cfg;
  nonsense.router_endpoint = "carrier-pigeon://nowhere";
  ApiServer third(nonsense, sink, state, &ctx);
  EXPECT_ANY_THROW(third.start());
}

TEST(ClientTimeouts, GivesUpAfterTheConfiguredAttempts) {
  zmq::context_t ctx;
  // Nobody listens on this endpoint: the client queues, waits, retries, then gives up.
  Client c(ctx, "tcp://127.0.0.1:1", {std::chrono::milliseconds{100}, 3, {}});
  const auto t0 = Clock::now();
  EXPECT_THROW(c.call(Ping{}), ClientTimeout);
  const auto ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  EXPECT_EQ(c.attempts_sent(), 3U);
  EXPECT_GE(ms, 290.0);
  EXPECT_LT(ms, 2000.0);
}

}  // namespace
}  // namespace rcs::api
