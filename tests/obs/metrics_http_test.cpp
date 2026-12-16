// GET /metrics over HTTP, including a scrape of a live 1 kHz control loop.
#include "rcs/obs/metrics_http.hpp"

#include <gtest/gtest.h>
#include <httplib.h>
// httplib.h pulls in glibc's <resolv.h>, which defines `_res` as a macro; Eigen (included below
// through the driver headers) uses `_res` as a parameter name.
#undef _res

#include <chrono>
#include <string>
#include <thread>

#include "prometheus_check.hpp"
#include "rcs/control/control_cycle.hpp"
#include "rcs/driver/fake_driver.hpp"
#include "rcs/obs/metrics.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::obs::MetricsHttpServer;
using rcs::obs::MetricsRegistry;
using rcs::testing::check_prometheus_text;

TEST(MetricsHttp, ServesMetricsAndHealthz) {
  MetricsRegistry registry;
  registry.counter("rcs_demo_total", "Demo.").inc(5);
  registry.histogram("rcs_demo_seconds", "Demo latency.").observe_ns(1234);
  MetricsHttpServer server(registry);
  const int port = server.start("127.0.0.1", 0);
  ASSERT_GT(port, 0);
  EXPECT_TRUE(server.running());

  httplib::Client client("127.0.0.1", port);
  client.set_connection_timeout(2);
  const auto res = client.Get("/metrics");
  ASSERT_TRUE(res) << httplib::to_string(res.error());
  EXPECT_EQ(res->status, 200);
  EXPECT_EQ(res->get_header_value("Content-Type"), MetricsRegistry::kContentType);
  const auto check = check_prometheus_text(res->body);
  ASSERT_TRUE(check.ok()) << check.report();
  EXPECT_EQ(check.value("rcs_demo_total"), 5.0);
  EXPECT_EQ(check.value("rcs_demo_seconds_count"), 1.0);

  const auto health = client.Get("/healthz");
  ASSERT_TRUE(health);
  EXPECT_EQ(health->status, 200);
  EXPECT_EQ(health->body, "ok\n");
  EXPECT_EQ(client.Get("/nope")->status, 404);
  EXPECT_EQ(server.scrapes(), 1U);

  server.stop();
  EXPECT_FALSE(server.running());
  server.stop();  // idempotent
  httplib::Client after("127.0.0.1", port);
  after.set_connection_timeout(1);
  EXPECT_FALSE(after.Get("/metrics"));
}

TEST(MetricsHttp, StartStopImmediatelyDoesNotHang) {
  MetricsRegistry registry;
  for (int i = 0; i < 20; ++i) {
    MetricsHttpServer server(registry);
    ASSERT_GT(server.start("127.0.0.1", 0), 0);
  }  // destructor stops
}

TEST(MetricsHttp, BindFailureThrows) {
  MetricsRegistry registry;
  MetricsHttpServer first(registry);
  const int port = first.start("127.0.0.1", 0);
  MetricsHttpServer second(registry);
  EXPECT_THROW(second.start("127.0.0.1", port), std::runtime_error);
  EXPECT_THROW(first.start("127.0.0.1", 0), std::logic_error);
}

TEST(MetricsHttp, ScrapesALiveControlLoop) {
  // The RT thread writes the metrics while the HTTP thread renders them (TSan covers the race).
  MetricsRegistry registry;
  rcs::driver::FakeDriver driver;
  rcs::control::ControlCycle cycle({}, driver, registry);
  rcs::rt::RtConfig config;
  config.priority = 0;
  config.lock_memory = false;
  config.warmup_cycles = 10;
  rcs::rt::RtThread rt(config, [&](const rcs::rt::CycleInfo& i) { return cycle.step(i); });
  rcs::obs::register_timing_metrics(registry, rt.stats());
  MetricsHttpServer server(registry);
  const int port = server.start("127.0.0.1", 0);
  rt.start();

  httplib::Client client("127.0.0.1", port);
  double last_cycles = -1.0;
  for (int i = 0; i < 5; ++i) {
    std::this_thread::sleep_for(60ms);
    cycle.heartbeat();
    const auto res = client.Get("/metrics");
    ASSERT_TRUE(res);
    const auto check = check_prometheus_text(res->body);
    ASSERT_TRUE(check.ok()) << check.report();
    const double cycles = check.value("rcs_loop_cycles_total");
    EXPECT_GT(cycles, last_cycles);
    last_cycles = cycles;
    EXPECT_EQ(check.value("rcs_state", {{"state", "Idle"}}), 1.0);
    EXPECT_GE(check.value("rcs_heartbeat_age_seconds"), 0.0);
    EXPECT_GT(check.value("rcs_loop_wakeup_latency_seconds_count"), 0.0);
  }
  rt.request_stop();
  rt.join();
}

}  // namespace
