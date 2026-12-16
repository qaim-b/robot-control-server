#include "rcs/rt/rt_thread.hpp"

#include <gtest/gtest.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rcs/rt/alloc_guard.hpp"
#include "rcs/rt/clock.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::rt::CycleInfo;
using rcs::rt::CycleResult;
using rcs::rt::RtConfig;
using rcs::rt::RtSetupReport;
using rcs::rt::RtThread;

RtConfig test_config() {
  RtConfig config;
  config.period = 1ms;
  config.priority = 80;  // falls back to SCHED_OTHER where not permitted (e.g. CI)
  config.warmup_cycles = 20;
  config.max_cycles = 100;
  config.name = "rcs_rt_test";
  return config;
}

CycleResult keep_going(const CycleInfo& /*info*/) {
  return CycleResult::kContinue;
}

void busy_wait_ns(std::int64_t ns) {
  const std::int64_t until = rcs::rt::now_ns() + ns;
  while (rcs::rt::now_ns() < until) {
  }
}

TEST(RtThread, RejectsInvalidConfig) {
  RtConfig c = test_config();
  EXPECT_THROW(RtThread(c, RtThread::CycleFn{}), std::invalid_argument);
  c.period = 0ns;
  EXPECT_THROW(RtThread(c, keep_going), std::invalid_argument);
  c = test_config();
  c.priority = 100;
  EXPECT_THROW(RtThread(c, keep_going), std::invalid_argument);
  c = test_config();
  c.cpu = -2;
  EXPECT_THROW(RtThread(c, keep_going), std::invalid_argument);
  c = test_config();
  c.stack_size = 4096;
  EXPECT_THROW(RtThread(c, keep_going), std::invalid_argument);
}

TEST(RtThread, RunsRequestedCyclesOnAnAbsoluteSchedule) {
  RtConfig config = test_config();
  config.max_cycles = 300;
  config.warmup_cycles = 50;
  std::vector<std::int64_t> scheduled(config.max_cycles, 0);  // preallocated: no RT allocation
  std::atomic<bool> flagged_in_loop{false};
  RtThread rt(config, [&](const CycleInfo& info) {
    if (info.cycle == 0) {
      flagged_in_loop.store(rcs::rt::thread_rt_flag(), std::memory_order_relaxed);
    }
    scheduled[info.cycle] = info.scheduled_ns;
    return CycleResult::kContinue;
  });
  const auto t0 = std::chrono::steady_clock::now();
  rt.start();
  rt.join();
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  EXPECT_FALSE(rt.running());
  EXPECT_EQ(rt.stats().cycles.load(), 300U);
  EXPECT_EQ(rt.stats().wakeup_latency.count(), 250U);
  EXPECT_EQ(rt.stats().loop_duration.count(), 250U);
  EXPECT_TRUE(flagged_in_loop.load());
  EXPECT_GE(elapsed, 299ms);
  EXPECT_LT(elapsed, 5s);
  const std::int64_t period = config.period.count();
  for (std::size_t i = 1; i < scheduled.size(); ++i) {
    const std::int64_t step = scheduled[i] - scheduled[i - 1];
    // Exactly one period, or a whole number of periods if an overrun skipped some.
    ASSERT_GE(step, period) << i;
    ASSERT_EQ(step % period, 0) << i;
  }
  EXPECT_GE(rt.stats().minor_faults_after_warmup.load(), 0);
}

TEST(RtThread, CallbackCanStopTheLoop) {
  RtConfig config = test_config();
  config.max_cycles = 0;
  RtThread rt(config, [](const CycleInfo& info) {
    return info.cycle == 10 ? CycleResult::kStop : CycleResult::kContinue;
  });
  rt.start();
  rt.join();
  EXPECT_EQ(rt.stats().cycles.load(), 11U);
}

TEST(RtThread, RequestStopFromAnotherThread) {
  RtConfig config = test_config();
  config.max_cycles = 0;
  RtThread rt(config, keep_going);
  rt.start();
  EXPECT_TRUE(rt.running());
  std::this_thread::sleep_for(50ms);
  rt.request_stop();
  rt.join();
  EXPECT_FALSE(rt.running());
  EXPECT_GT(rt.stats().cycles.load(), 10U);
}

TEST(RtThread, StartTwiceThrows) {
  RtThread rt(test_config(), keep_going);
  rt.start();
  EXPECT_THROW(rt.start(), std::logic_error);
}

TEST(RtThread, CountsOverrunsAndSkipsMissedPeriods) {
  RtConfig config = test_config();
  config.priority = 0;  // busy-waiting below; keep it off SCHED_FIFO
  config.period = 2ms;
  config.max_cycles = 60;
  config.warmup_cycles = 5;
  std::vector<std::int64_t> scheduled(config.max_cycles, 0);
  std::vector<std::int64_t> body_end(config.max_cycles, 0);
  std::vector<char> flagged(config.max_cycles, 0);
  RtThread rt(config, [&](const CycleInfo& info) {
    scheduled[info.cycle] = info.scheduled_ns;
    flagged[info.cycle] = info.previous_overran ? 1 : 0;
    if (info.cycle == 20 || info.cycle == 30 || info.cycle == 40) {
      busy_wait_ns(5'000'000);  // 2.5 periods
      body_end[info.cycle] = rcs::rt::now_ns();
    }
    return CycleResult::kContinue;
  });
  rt.start();
  rt.join();
  // Each 5 ms body overruns once and skips at least two period boundaries.
  EXPECT_GE(rt.stats().overruns.load(), 3U);
  EXPECT_GE(rt.stats().missed_periods.load(), 6U);
  // After an overrun the loop must wake at the first period boundary after the body finished:
  // no burst of back-to-back catch-up cycles. Unpreempted, that is 3 periods (5 ms body, 2 ms
  // period). The expectation is derived from the measured end of the body rather than fixed at
  // 3 periods because this test runs SCHED_OTHER: on a loaded machine the busy-wait itself can be
  // preempted and end later (seen once in a release run, which then correctly skipped to the 5th
  // boundary). The loop reads the clock just after the callback returns, so a boundary falling in
  // that gap legitimately gives one period more.
  const std::int64_t period = config.period.count();
  for (const std::size_t c : {std::size_t{20}, std::size_t{30}, std::size_t{40}}) {
    const std::int64_t first_boundary = ((body_end[c] - scheduled[c]) / period + 1) * period;
    const std::int64_t step = scheduled[c + 1] - scheduled[c];
    EXPECT_GE(step, 3 * period) << "cycle " << c;
    EXPECT_TRUE(step == first_boundary || step == first_boundary + period)
        << "cycle " << c << ": step " << step << " ns, first boundary after the body "
        << first_boundary << " ns";
  }
  for (std::size_t i = 1; i < scheduled.size(); ++i) {
    ASSERT_EQ((scheduled[i] - scheduled[0]) % period, 0) << i;
    // CycleInfo::previous_overran is set exactly when the loop skipped periods before cycle i.
    EXPECT_EQ(flagged[i] != 0, scheduled[i] - scheduled[i - 1] > period) << "cycle " << i;
  }
  EXPECT_TRUE(flagged[21] != 0 && flagged[31] != 0 && flagged[41] != 0);
  EXPECT_EQ(flagged[0], 0);
}

TEST(RtThread, SetupReportMatchesTheRealSchedulingPolicyAndCpu) {
  RtConfig config = test_config();
  config.priority = 50;
  config.cpu = 1;
  config.max_cycles = 5;
  std::atomic<int> policy{-1};
  std::atomic<int> priority{-1};
  std::atomic<int> cpu{-1};
  RtThread rt(config, [&](const CycleInfo& info) {
    if (info.cycle == 0) {
      int pol = 0;
      sched_param param{};
      pthread_getschedparam(pthread_self(), &pol, &param);
      policy.store(pol);
      priority.store(param.sched_priority);
      cpu.store(sched_getcpu());
    }
    return CycleResult::kContinue;
  });
  const RtSetupReport report = rt.start();
  rt.join();
  if (report.sched_fifo) {
    EXPECT_EQ(policy.load(), SCHED_FIFO);
    EXPECT_EQ(priority.load(), 50);
    EXPECT_EQ(report.priority, 50);
  } else {
    EXPECT_EQ(policy.load(), SCHED_OTHER);
    EXPECT_NE(report.sched_error, 0);
  }
  if (report.pinned) {
    EXPECT_EQ(cpu.load(), 1);
  }
  EXPECT_EQ(report.alloc_guard_armed, rcs::rt::alloc_guard_compiled_in());
  EXPECT_GT(report.stack_prefaulted_bytes, 0U);
}

TEST(RtThread, FallsBackWithWarningWhenCpuDoesNotExist) {
  RtConfig config = test_config();
  config.cpu = 1000;  // below CPU_SETSIZE, but no such CPU
  config.max_cycles = 20;
  RtThread rt(config, keep_going);
  testing::internal::CaptureStderr();
  const RtSetupReport report = rt.start();
  rt.join();
  const std::string log = testing::internal::GetCapturedStderr();
  EXPECT_TRUE(report.pin_requested);
  EXPECT_FALSE(report.pinned);
  EXPECT_EQ(report.affinity_error, EINVAL);
  EXPECT_FALSE(report.fully_applied());
  EXPECT_NE(log.find("cannot pin to CPU 1000"), std::string::npos) << log;
  EXPECT_EQ(rt.stats().cycles.load(), 20U);  // the loop still ran
}

TEST(RtThread, RequireRtThrowsInsteadOfFallingBack) {
  RtConfig config = test_config();
  config.cpu = 1000;
  config.require_rt = true;
  std::atomic<int> calls{0};
  RtThread rt(config, [&](const CycleInfo&) {
    calls.fetch_add(1);
    return CycleResult::kContinue;
  });
  testing::internal::CaptureStderr();
  EXPECT_THROW(rt.start(), std::runtime_error);
  testing::internal::GetCapturedStderr();
  EXPECT_EQ(calls.load(), 0);
  EXPECT_EQ(rt.stats().cycles.load(), 0U);
  EXPECT_FALSE(rt.running());
}

// Acceptance check: after warm-up the RT thread takes no page faults (getrusage RUSAGE_THREAD).
TEST(RtThread, NoPageFaultsAfterWarmup) {
#if defined(__has_feature)
#if __has_feature(thread_sanitizer)
  // TSan logs every instrumented memory access into per-thread trace buffers that its runtime
  // maps lazily while the program runs; that alone gave a steady 37 minor faults here. The same
  // test reports 0 on dev, clang-dev and asan (where mlockall is also a no-op), so the faults
  // belong to the TSan runtime, not to the RT loop. The race checks still run in other tests.
  GTEST_SKIP() << "page faults of the TSan runtime's own trace buffers would be counted";
#endif
#endif
  RtConfig config = test_config();
  config.warmup_cycles = 200;
  config.max_cycles = 1200;
  config.fault_sample_every = 100;
  // Working set the body touches every cycle, faulted in before the loop starts.
  std::vector<std::uint64_t> working_set(64 * 1024, 1);
  rcs::rt::LatencyHistogram body_hist;
  RtThread rt(config, [&](const CycleInfo& info) {
    std::uint64_t acc = 0;
    for (std::size_t i = 0; i < working_set.size(); i += 64) {
      working_set[i] += info.cycle;
      acc += working_set[i];
    }
    body_hist.record(static_cast<std::int64_t>(acc % 1000));
    return CycleResult::kContinue;
  });
  const RtSetupReport report = rt.start();
  rt.join();
  std::printf("memory_locked=%d minor=%lld major=%lld\n", report.memory_locked,
              static_cast<long long>(rt.stats().minor_faults_after_warmup.load()),
              static_cast<long long>(rt.stats().major_faults_after_warmup.load()));
  EXPECT_EQ(rt.stats().minor_faults_after_warmup.load(), 0);
  EXPECT_EQ(rt.stats().major_faults_after_warmup.load(), 0);
}

// Negative control for the check above: touching fresh pages after warm-up is counted.
TEST(RtThread, PageFaultCounterSeesFreshPages) {
  munlockall();  // undo MCL_FUTURE from an earlier test in this process, if any
  constexpr std::size_t kPages = 256;
  const auto page = static_cast<std::size_t>(sysconf(_SC_PAGESIZE));
  void* region =
      mmap(nullptr, kPages * page, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  ASSERT_NE(region, MAP_FAILED);
  madvise(region, kPages * page, MADV_NOHUGEPAGE);  // one fault per 4 KiB page, not per 2 MiB
  auto* bytes = static_cast<volatile unsigned char*>(region);

  RtConfig config = test_config();
  config.lock_memory = false;
  config.warmup_cycles = 10;
  config.max_cycles = 10 + kPages;
  RtThread rt(config, [&](const CycleInfo& info) {
    if (info.cycle >= 10) {
      bytes[(info.cycle - 10) * page] = 1;  // first touch of a new page each cycle
    }
    return CycleResult::kContinue;
  });
  rt.start();
  rt.join();
  munmap(region, kPages * page);
  EXPECT_GE(rt.stats().minor_faults_after_warmup.load(), static_cast<std::int64_t>(kPages / 2));
}

// Readers may look at the stats while the loop runs (TSan checks this is race-free).
TEST(RtThread, StatsCanBeReadWhileRunning) {
  RtConfig config = test_config();
  config.period = 200us;
  config.max_cycles = 2000;
  config.warmup_cycles = 0;
  RtThread rt(config, keep_going);
  rt.start();
  std::uint64_t last = 0;
  std::uint64_t last_samples = 0;
  bool monotone = true;
  while (rt.running()) {
    const std::uint64_t cycles = rt.stats().cycles.load(std::memory_order_relaxed);
    const std::uint64_t samples = rt.stats().wakeup_latency.snapshot().total();
    monotone = monotone && cycles >= last && samples >= last_samples;
    last_samples = samples;
    last = cycles;
  }
  rt.join();
  EXPECT_TRUE(monotone);
  EXPECT_EQ(rt.stats().wakeup_latency.count(), 2000U);
}

}  // namespace
