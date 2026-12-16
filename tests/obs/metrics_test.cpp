// Metrics registry: Prometheus text format, histogram bucket maths, registration errors, and the
// RT-safety of the write side.
#include "rcs/obs/metrics.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <string>
#include <thread>

#include "prometheus_check.hpp"
#include "rcs/rt/alloc_guard.hpp"

namespace {

using rcs::obs::MetricsRegistry;
using rcs::testing::check_prometheus_text;

MetricsRegistry& populated(MetricsRegistry& r) {
  r.counter("rcs_test_events_total", "Events.", {{"kind", "a"}}).inc(3);
  r.counter("rcs_test_events_total", "Events.", {{"kind", "b"}}).inc();
  r.gauge("rcs_test_temperature", "A gauge with an awkward label.",
          {{"where", "say \"hi\"\\ back\nslash"}})
      .set(-2.5);
  r.gauge_fn("rcs_test_fn_gauge", "Read at scrape time.", {}, [] { return 42.0; });
  r.counter_fn("rcs_test_fn_total", "Read at scrape time.", {}, [] { return 7.0; });
  auto& h = r.histogram("rcs_test_latency_seconds", "Latency.\nSecond help line.");
  for (const std::int64_t ns : {500, 500, 500, 1500, 1500, 30'000, 2'000'000'000}) {
    h.observe_ns(ns);
  }
  return r;
}

TEST(Metrics, RenderPassesTheFormatChecker) {
  MetricsRegistry r;
  const std::string text = populated(r).render();
  const auto check = check_prometheus_text(text);
  ASSERT_TRUE(check.ok()) << check.report() << "\n---\n" << text;
  EXPECT_EQ(check.families.size(), 5U);
  EXPECT_EQ(check.value("rcs_test_events_total", {{"kind", "a"}}), 3.0);
  EXPECT_EQ(check.value("rcs_test_events_total", {{"kind", "b"}}), 1.0);
  EXPECT_EQ(check.value("rcs_test_temperature"), -2.5);
  EXPECT_EQ(check.value("rcs_test_fn_gauge"), 42.0);
  EXPECT_EQ(check.value("rcs_test_fn_total"), 7.0);
  // Escaping round-trips through the checker's parser.
  bool found = false;
  for (const auto& s : check.samples) {
    if (s.name == "rcs_test_temperature") {
      found = s.labels.at("where") == "say \"hi\"\\ back\nslash";
    }
  }
  EXPECT_TRUE(found);
  EXPECT_NE(text.find("# HELP rcs_test_latency_seconds Latency.\\nSecond help line.\n"),
            std::string::npos);
  EXPECT_NE(text.find("# TYPE rcs_test_latency_seconds histogram\n"), std::string::npos);
}

TEST(Metrics, HistogramBucketsAreCumulativeInSeconds) {
  MetricsRegistry r;
  const auto check = check_prometheus_text(populated(r).render());
  ASSERT_TRUE(check.ok()) << check.report();
  const std::string b = "rcs_test_latency_seconds_bucket";
  EXPECT_EQ(check.value(b, {{"le", "1e-06"}}), 3.0);    // 3 x 500 ns
  EXPECT_EQ(check.value(b, {{"le", "2.5e-06"}}), 5.0);  // + 2 x 1.5 us
  EXPECT_EQ(check.value(b, {{"le", "2.5e-05"}}), 5.0);
  EXPECT_EQ(check.value(b, {{"le", "5e-05"}}), 6.0);  // + 30 us
  EXPECT_EQ(check.value(b, {{"le", "0.1"}}), 6.0);
  EXPECT_EQ(check.value(b, {{"le", "+Inf"}}), 7.0);  // + 2 s
  EXPECT_EQ(check.value("rcs_test_latency_seconds_count"), 7.0);
  EXPECT_NEAR(check.value("rcs_test_latency_seconds_sum"), (1500 + 3000 + 30'000 + 2e9) * 1e-9,
              1e-12);
}

TEST(Metrics, ValueOnABoundGoesToTheNextBucket) {
  // 1000 ns sits in the fine bucket [992, 1008), which straddles le=1e-6: it is counted in the
  // next bound (documented: at most 1/32 of the bound off).
  MetricsRegistry r;
  r.histogram("rcs_edge_seconds", "Edge.").observe_ns(1000);
  const auto check = check_prometheus_text(r.render());
  ASSERT_TRUE(check.ok()) << check.report();
  EXPECT_EQ(check.value("rcs_edge_seconds_bucket", {{"le", "1e-06"}}), 0.0);
  EXPECT_EQ(check.value("rcs_edge_seconds_bucket", {{"le", "2.5e-06"}}), 1.0);
}

TEST(Metrics, HistogramViewExportsAnExistingHistogram) {
  rcs::rt::LatencyHistogram external;
  external.record(700'000);  // 0.7 ms
  MetricsRegistry r;
  r.histogram_view("rcs_view_seconds", "View.", {{"loop", "rt"}}, external, {1e-4, 1e-3});
  const auto check = check_prometheus_text(r.render());
  ASSERT_TRUE(check.ok()) << check.report();
  // le values use the shortest round-trip form: 1e-4 prints as "1e-04", 1e-3 as "0.001".
  EXPECT_EQ(check.value("rcs_view_seconds_bucket", {{"le", "1e-04"}, {"loop", "rt"}}), 0.0);
  EXPECT_EQ(check.value("rcs_view_seconds_bucket", {{"le", "0.001"}, {"loop", "rt"}}), 1.0);
  external.record(5'000'000);
  EXPECT_EQ(check_prometheus_text(r.render()).value("rcs_view_seconds_count"), 2.0);
}

TEST(Metrics, TimingMetricsOfTheRtLoop) {
  rcs::rt::TimingStats stats;
  stats.wakeup_latency.record(12'000);
  stats.loop_duration.record(3'000);
  stats.cycles.store(1000);
  stats.overruns.store(2);
  MetricsRegistry r;
  rcs::obs::register_timing_metrics(r, stats);
  const auto check = check_prometheus_text(r.render());
  ASSERT_TRUE(check.ok()) << check.report();
  EXPECT_EQ(check.value("rcs_loop_cycles_total"), 1000.0);
  EXPECT_EQ(check.value("rcs_loop_overruns_total"), 2.0);
  EXPECT_EQ(check.value("rcs_loop_wakeup_latency_seconds_count"), 1.0);
  EXPECT_EQ(check.value("rcs_rt_page_faults_after_warmup", {{"type", "minor"}}), -1.0);
}

TEST(Metrics, RegistrationErrors) {
  MetricsRegistry r;
  r.counter("rcs_ok_total", "Ok.");
  EXPECT_THROW(r.counter("1bad", "x"), std::invalid_argument);
  EXPECT_THROW(r.counter("rcs bad", "x"), std::invalid_argument);
  EXPECT_THROW(r.counter("rcs_ok_total", "Ok."), std::invalid_argument);          // duplicate
  EXPECT_THROW(r.counter("rcs_ok_total", "Other help."), std::invalid_argument);  // help
  EXPECT_THROW(r.gauge("rcs_ok_total", "Ok."), std::invalid_argument);            // type
  EXPECT_THROW(r.gauge("rcs_g", "g", {{"__reserved", "x"}}), std::invalid_argument);
  EXPECT_THROW(r.gauge("rcs_g", "g", {{"a", "1"}, {"a", "2"}}), std::invalid_argument);
  EXPECT_THROW(r.histogram("rcs_h_seconds", "h", {{"le", "1"}}), std::invalid_argument);
  EXPECT_THROW(r.histogram("rcs_h2_seconds", "h", {}, {1e-3, 1e-4}), std::invalid_argument);
  r.histogram("rcs_lat_seconds", "h");
  EXPECT_THROW(r.counter("rcs_lat_seconds_count", "x"), std::invalid_argument);
  EXPECT_THROW(r.gauge_fn("rcs_fn", "f", {}, nullptr), std::invalid_argument);
  // A failed registration leaves the registry valid.
  EXPECT_TRUE(check_prometheus_text(r.render()).ok());
}

TEST(Metrics, FormatValue) {
  EXPECT_EQ(rcs::obs::format_value(0.0), "0");
  EXPECT_EQ(rcs::obs::format_value(12345.0), "12345");
  EXPECT_EQ(rcs::obs::format_value(-3.0), "-3");
  EXPECT_EQ(rcs::obs::format_value(0.25), "0.25");
  EXPECT_EQ(rcs::obs::format_value(1e-6), "1e-06");
  EXPECT_EQ(rcs::obs::format_value(std::numeric_limits<double>::infinity()), "+Inf");
  EXPECT_EQ(rcs::obs::format_value(-std::numeric_limits<double>::infinity()), "-Inf");
  EXPECT_EQ(rcs::obs::format_value(std::nan("")), "NaN");
}

TEST(Metrics, CheckerCatchesBrokenText) {
  // Negative controls: the checker must reject each of these, or passing it would prove nothing.
  const char* broken[] = {
      "rcs_x 1\n",                                                            // no TYPE
      "# TYPE rcs_x gauge\nrcs_x 1",                                          // no final newline
      "# TYPE rcs_x_total counter\nrcs_x_total -1\n",                         // negative counter
      "# TYPE rcs_x counter\nrcs_x 1\n",                                      // no _total
      "# TYPE rcs_x gauge\nrcs_x{a=\"1} 1\n",                                 // unterminated
      "# TYPE rcs_x gauge\nrcs_x{a=1} 1\n",                                   // unquoted
      "# TYPE rcs_x gauge\nrcs_x 1\n# TYPE rcs_y gauge\nrcs_y 1\nrcs_x 2\n",  // split family
      "# TYPE rcs_x gauge\nrcs_x 1\nrcs_x 2\n",                               // duplicate series
      "# TYPE rcs_x gauge\n# TYPE rcs_x gauge\nrcs_x 1\n",                    // repeated TYPE
      "# TYPE rcs_h histogram\nrcs_h_bucket{le=\"1\"} 2\nrcs_h_bucket{le=\"2\"} 1\n"
      "rcs_h_bucket{le=\"+Inf\"} 2\nrcs_h_sum 1\nrcs_h_count 2\n",  // not cumulative
      "# TYPE rcs_h histogram\nrcs_h_bucket{le=\"1\"} 2\nrcs_h_sum 1\nrcs_h_count 2\n",  // no +Inf
      "# TYPE rcs_h histogram\nrcs_h_bucket{le=\"+Inf\"} 2\nrcs_h_sum 1\nrcs_h_count 3\n",  // count
      "# TYPE rcs_h histogram\nrcs_h_bucket{le=\"+Inf\"} 2\nrcs_h_count 2\n",  // no _sum
      "# TYPE rcs_h histogram\nrcs_h_bucket{le=\"2\"} 1\nrcs_h_bucket{le=\"1\"} 1\n"
      "rcs_h_bucket{le=\"+Inf\"} 1\nrcs_h_sum 1\nrcs_h_count 1\n",  // le order
  };
  for (const char* text : broken) {
    EXPECT_FALSE(check_prometheus_text(text).ok()) << "accepted:\n" << text;
  }
  EXPECT_TRUE(check_prometheus_text("# HELP rcs_x X.\n# TYPE rcs_x gauge\nrcs_x 1\n").ok());
}

TEST(Metrics, WriteSideDoesNotAllocate) {
  MetricsRegistry r;
  auto& c = r.counter("rcs_c_total", "c");
  auto& g = r.gauge("rcs_g", "g");
  auto& h = r.histogram("rcs_h_seconds", "h");
  {
    const rcs::rt::ScopedRtFlag rt;
    for (int i = 0; i < 10000; ++i) {
      c.inc();
      g.set(i);
      h.observe_ns(i * 100);
    }
  }
  EXPECT_EQ(c.value(), 10000U);
  EXPECT_EQ(g.value(), 9999.0);
  EXPECT_EQ(h.data().count(), 10000U);
}

TEST(Metrics, RenderWhileAWriterRunsStaysValid) {
  // One RT-style writer, one exporter rendering concurrently (TSan checks the data races).
  MetricsRegistry r;
  auto& c = r.counter("rcs_c_total", "c");
  auto& g = r.gauge("rcs_g", "g");
  auto& h = r.histogram("rcs_h_seconds", "h");
  std::atomic<bool> stop{false};
  std::thread writer([&] {
    const rcs::rt::ScopedRtFlag rt;
    std::int64_t i = 0;
    while (!stop.load(std::memory_order_relaxed)) {
      c.inc();
      g.set(static_cast<double>(i));
      h.observe_ns((i++ % 5000) * 1000);
    }
  });
  double last_count = 0.0;
  for (int i = 0; i < 200; ++i) {
    const auto check = check_prometheus_text(r.render());
    ASSERT_TRUE(check.ok()) << check.report();
    const double count = check.value("rcs_c_total");
    EXPECT_GE(count, last_count);  // counters never go backwards between scrapes
    last_count = count;
  }
  stop.store(true);
  writer.join();
}

}  // namespace
