// Heartbeat watchdog and RT overrun policy.
#include "rcs/safety/watchdog.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <thread>
#include <vector>

#include "rcs/rt/alloc_guard.hpp"
#include "rcs/safety/overrun_policy.hpp"

namespace {

using rcs::safety::HeartbeatWatchdog;
using rcs::safety::OverrunPolicy;

constexpr std::int64_t kMs = 1'000'000;

TEST(HeartbeatWatchdog, RejectsNonPositiveTimeout) {
  EXPECT_THROW(HeartbeatWatchdog(0), std::invalid_argument);
  EXPECT_THROW(HeartbeatWatchdog(-5), std::invalid_argument);
}

TEST(HeartbeatWatchdog, NeverExpiresWhileDisarmed) {
  HeartbeatWatchdog w(100 * kMs);
  EXPECT_FALSE(w.armed());
  EXPECT_FALSE(w.expired(1'000'000 * kMs));
  EXPECT_EQ(w.deadline_ns(), HeartbeatWatchdog::kNever);
}

TEST(HeartbeatWatchdog, ArmingGivesAFullTimeoutWindow) {
  HeartbeatWatchdog w(100 * kMs);
  w.beat_at(0);       // an old heartbeat...
  w.arm(1000 * kMs);  // ...does not make a fresh supervision expire at once
  EXPECT_EQ(w.deadline_ns(), 1100 * kMs);
  EXPECT_FALSE(w.expired(1100 * kMs));  // deadline itself is still fine
  EXPECT_TRUE(w.expired(1100 * kMs + 1));
}

TEST(HeartbeatWatchdog, HeartbeatsPushTheDeadline) {
  HeartbeatWatchdog w(100 * kMs);
  w.arm(0);
  for (std::int64_t t = 0; t <= 1000 * kMs; t += 50 * kMs) {
    w.beat_at(t);
    EXPECT_FALSE(w.expired(t + 99 * kMs)) << t;
  }
  EXPECT_EQ(w.last_beat_ns(), 1000 * kMs);
  EXPECT_EQ(w.age_ns(1040 * kMs), 40 * kMs);
  EXPECT_FALSE(w.expired(1100 * kMs));
  EXPECT_TRUE(w.expired(1100 * kMs + 1));
  w.disarm();
  EXPECT_FALSE(w.expired(5000 * kMs));
}

TEST(HeartbeatWatchdog, StaleBeatNeverMovesTheTimeBackwards) {
  HeartbeatWatchdog w(10 * kMs);
  w.beat_at(500 * kMs);
  w.beat_at(400 * kMs);  // late delivery from another thread
  EXPECT_EQ(w.last_beat_ns(), 500 * kMs);
  EXPECT_EQ(HeartbeatWatchdog(1).age_ns(0), -1);  // never beaten
}

TEST(HeartbeatWatchdog, ConcurrentBeatsKeepTheMaximum) {
  HeartbeatWatchdog w(10 * kMs);
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&w, t] {
      for (std::int64_t i = 0; i < 100000; ++i) {
        w.beat_at(i * 4 + t);
      }
    });
  }
  for (auto& th : threads) {
    th.join();
  }
  EXPECT_EQ(w.last_beat_ns(), 99999 * 4 + 3);
}

TEST(HeartbeatWatchdog, RtSideDoesNotAllocate) {
  HeartbeatWatchdog w(10 * kMs);
  int expired = 0;
  {
    const rcs::rt::ScopedRtFlag rt;
    w.arm(0);
    for (std::int64_t t = 0; t < 1000 * kMs; t += kMs) {
      expired += w.expired(t) ? 1 : 0;
    }
  }
  EXPECT_EQ(expired, 1000 - 11);
}

TEST(OverrunPolicy, FiresOnceWhenTheRunReachesTheLimit) {
  OverrunPolicy p(5);
  int fired = 0;
  for (int i = 0; i < 4; ++i) {
    fired += p.update(true) ? 1 : 0;
  }
  EXPECT_EQ(fired, 0);
  EXPECT_EQ(p.consecutive(), 4U);
  EXPECT_TRUE(p.update(true));  // 5th in a row
  for (int i = 0; i < 20; ++i) {
    fired += p.update(true) ? 1 : 0;  // the same storm is not reported again
  }
  EXPECT_EQ(fired, 0);
  EXPECT_EQ(p.longest(), 25U);
}

TEST(OverrunPolicy, IsolatedOverrunsNeverFire) {
  OverrunPolicy p(3);
  for (int i = 0; i < 1000; ++i) {
    EXPECT_FALSE(p.update(i % 3 != 0));  // two late, one on time, repeated
  }
  EXPECT_EQ(p.longest(), 2U);
}

TEST(OverrunPolicy, ResetStartsANewRunAndZeroDisables) {
  OverrunPolicy p(2);
  EXPECT_FALSE(p.update(true));
  p.reset();
  EXPECT_FALSE(p.update(true));
  EXPECT_TRUE(p.update(true));
  OverrunPolicy off(0);
  for (int i = 0; i < 100; ++i) {
    EXPECT_FALSE(off.update(true));
  }
}

}  // namespace
