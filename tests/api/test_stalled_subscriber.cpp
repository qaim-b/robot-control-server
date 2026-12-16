// Backpressure on the state stream: a subscriber that stops reading must not grow the server's
// memory or slow it down. The PUB high-water mark (and a bounded kernel send buffer on tcp) caps
// what can queue for that subscriber; beyond it PUB drops messages for that subscriber only.
//
// Each test prints one "STALLED_SUB ..." line; bench/api/run_stalled_sub.sh saves them to
// docs/results/m4_stalled_sub.txt.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <zmq.hpp>

#include "fakes.hpp"
#include "rcs/api/client.hpp"
#include "rcs/api/server.hpp"

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define RCS_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
#define RCS_SANITIZED 1
#endif
#endif
#ifndef RCS_SANITIZED
#define RCS_SANITIZED 0
#endif

namespace rcs::api {
namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

long rss_kb() {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("VmRSS:", 0) == 0) return std::stol(line.substr(6));
  }
  return -1;
}

struct Outcome {
  std::uint64_t published = 0;
  std::uint64_t received_after_stall = 0;
  long rss_growth_kb = 0;
  double ping_p50_ms = 0, ping_p99_ms = 0, ping_max_ms = 0;
  std::size_t pings = 0;
  double publish_rate = 0;
  std::uint64_t ticks_missed = 0;
};

// Run a server publishing at `rate_hz` with one SUB that never reads for `stall`, while a client
// pings every 5 ms. Then drain the SUB and count what had queued for it.
Outcome run(const std::string& transport, int hwm, int kernel_buf, double rate_hz,
            std::chrono::milliseconds stall) {
  zmq::context_t ctx;
  test::FakeSink sink;
  test::FakeState state;
  ApiServerConfig cfg;
  if (transport == "inproc") {
    cfg.router_endpoint = "inproc://stall-router";
    cfg.pub_endpoint = "inproc://stall-pub";
  } else {
    cfg.router_endpoint = "tcp://127.0.0.1:*";
    cfg.pub_endpoint = "tcp://127.0.0.1:*";
  }
  cfg.publish_rate_hz = rate_hz;
  cfg.pub_sndhwm = hwm;
  cfg.pub_sndbuf_bytes = kernel_buf;
  ApiServer server(cfg, sink, state, &ctx);
  server.start();

  zmq::socket_t sub(ctx, zmq::socket_type::sub);
  sub.set(zmq::sockopt::linger, 0);
  sub.set(zmq::sockopt::rcvhwm, hwm);
  if (kernel_buf > 0) sub.set(zmq::sockopt::rcvbuf, kernel_buf);
  sub.set(zmq::sockopt::subscribe, "");
  sub.connect(server.pub_endpoint());
  // Wait until the subscription is live, then read nothing more.
  zmq::message_t m;
  sub.set(zmq::sockopt::rcvtimeo, 2000);
  EXPECT_TRUE(sub.recv(m));

  Client client(ctx, server.router_endpoint(), {std::chrono::milliseconds{2000}, 1, {}});
  const long rss0 = rss_kb();
  const auto p0 = server.stats().published;
  const auto t0 = Clock::now();
  std::vector<double> ping_ms;
  while (Clock::now() - t0 < stall) {
    const auto a = Clock::now();
    EXPECT_EQ(client.call(Ping{}).code, ErrorCode::kOk);
    ping_ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - a).count());
    std::this_thread::sleep_for(5ms);
  }
  const double secs = std::chrono::duration<double>(Clock::now() - t0).count();
  // FakeState numbers its snapshots and only the publisher reads it here, so every message
  // published during the stall has sequence <= last_seq.
  const std::uint64_t last_seq = state.calls();
  Outcome o;
  o.published = server.stats().published - p0;
  o.publish_rate = static_cast<double>(o.published) / secs;
  o.ticks_missed = server.stats().publish_ticks_missed;
  o.rss_growth_kb = rss_kb() - rss0;

  // Now read: everything that had queued for the stalled subscriber comes first (FIFO), then
  // messages published after the stall. The server keeps running so nothing is discarded by a
  // socket close.
  sub.set(zmq::sockopt::rcvtimeo, 500);
  while (sub.recv(m)) {
    auto d = decode_state(ByteView(static_cast<const std::uint8_t*>(m.data()), m.size()));
    if (!d) continue;
    if (d.value->sequence > last_seq) break;
    ++o.received_after_stall;
  }
  server.stop();

  std::sort(ping_ms.begin(), ping_ms.end());
  o.pings = ping_ms.size();
  o.ping_p50_ms = ping_ms[ping_ms.size() / 2];
  o.ping_p99_ms = ping_ms[std::min(ping_ms.size() - 1, ping_ms.size() * 99 / 100)];
  o.ping_max_ms = ping_ms.back();
  std::printf(
      "STALLED_SUB transport=%s hwm=%d kernel_buf=%d rate_hz=%.0f stall_s=%.1f published=%llu "
      "publish_rate=%.1f ticks_missed=%llu queued_for_stalled_sub=%llu rss_growth_kb=%ld pings=%zu "
      "ping_p50_ms=%.3f ping_p99_ms=%.3f ping_max_ms=%.3f sanitized=%d\n",
      transport.c_str(), hwm, kernel_buf, rate_hz, secs,
      static_cast<unsigned long long>(o.published), o.publish_rate,
      static_cast<unsigned long long>(o.ticks_missed),
      static_cast<unsigned long long>(o.received_after_stall), o.rss_growth_kb, o.pings,
      o.ping_p50_ms, o.ping_p99_ms, o.ping_max_ms, RCS_SANITIZED);
  return o;
}

constexpr double kRate = 2000.0;

TEST(StalledSubscriber, InprocQueueIsCappedByTheHighWaterMark) {
  const int hwm = 16;
  const Outcome o = run("inproc", hwm, 0, kRate, 2s);
  EXPECT_GT(o.published, 3000U);  // ~4000 at 2 kHz: publishing never stalled
  // inproc has no kernel buffer: the pipe holds at most sndhwm + rcvhwm messages.
  EXPECT_LE(o.received_after_stall, static_cast<std::uint64_t>(2 * hwm));
  EXPECT_LT(o.ping_max_ms, 250.0);  // requests kept being served (generous for sanitizers)
}

TEST(StalledSubscriber, InprocControlWithoutHwmQueuesEverything) {
  // Control experiment: with the HWM disabled (0 = unlimited) every message queues for the
  // stalled subscriber, i.e. memory grows with time. This is what the HWM prevents.
  const Outcome o = run("inproc", 0, 0, kRate, 2s);
  EXPECT_GE(o.received_after_stall + 2, o.published);
}

TEST(StalledSubscriber, TcpQueueAndMemoryStayBounded) {
  const int hwm = 64;
  const int kernel_buf = 16 * 1024;
  const Outcome o = run("tcp", hwm, kernel_buf, kRate, 3s);
  EXPECT_GT(o.published, 4500U);  // ~6000 at 2 kHz
  // ZeroMQ pipe (sndhwm + rcvhwm) + kernel socket buffers (~4x16 KiB after Linux doubling, about
  // 290 B per message) + I/O batching: a few hundred messages at most, never all 6000.
  EXPECT_LT(o.received_after_stall, 1000U);
  EXPECT_LT(o.received_after_stall, o.published / 4);
  EXPECT_LT(o.ping_max_ms, 250.0);
  if (!RCS_SANITIZED) {
    // ASan's quarantine and TSan's shadow memory make RSS meaningless; plain builds only.
    EXPECT_LT(o.rss_growth_kb, 4096);
  }
}

TEST(StalledSubscriber, TcpControlWithoutHwmGrowsWithTime) {
  // Same as above with no HWM and default kernel buffers: everything queues in the server.
  const Outcome o = run("tcp", 0, 0, kRate, 3s);
  EXPECT_GT(o.received_after_stall, o.published / 2);
}

}  // namespace
}  // namespace rcs::api
