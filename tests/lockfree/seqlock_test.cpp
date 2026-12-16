#include "rcs/lockfree/seqlock.hpp"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <thread>

#include "rcs/rt/alloc_guard.hpp"
#include "stress.hpp"

namespace {

using rcs::lockfree::Seqlock;

struct ArmState {  // what the RT thread will publish: 6-DoF q, qd, tau + time + status
  std::array<double, 6> q{};
  std::array<double, 6> qd{};
  std::array<double, 6> tau{};
  std::int64_t stamp_ns{0};
  std::uint32_t status{0};
};

struct Odd13 {  // size not a multiple of 8
  char bytes[13]{};
};

TEST(Seqlock, StartsWithTheInitialValueAtVersionZero) {
  ArmState init;
  init.q[0] = 1.5;
  const Seqlock<ArmState> lock(init);
  std::uint64_t version = 99;
  const ArmState s = lock.load(&version);
  EXPECT_EQ(version, 0U);
  EXPECT_DOUBLE_EQ(s.q[0], 1.5);
}

TEST(Seqlock, StoreThenLoadRoundTripsAndVersionAdvancesByTwo) {
  Seqlock<ArmState> lock;
  for (int i = 1; i <= 5; ++i) {
    ArmState s;
    s.q.fill(i * 0.1);
    s.tau[5] = -i;
    s.stamp_ns = i * 1000;
    s.status = static_cast<std::uint32_t>(i);
    lock.store(s);
    std::uint64_t version = 0;
    ArmState got;
    ASSERT_TRUE(lock.try_load(got, &version));  // no writer running: first attempt succeeds
    EXPECT_EQ(version, 2U * static_cast<std::uint64_t>(i));
    EXPECT_EQ(lock.version(), version);
    EXPECT_EQ(std::memcmp(&got, &s, sizeof s), 0);
  }
}

TEST(Seqlock, HandlesSizesThatAreNotAMultipleOfEightBytes) {
  static_assert(Seqlock<Odd13>::kWords == 2);
  Odd13 v;
  std::memcpy(v.bytes, "hello, world", 13);
  Seqlock<Odd13> lock;
  lock.store(v);
  const Odd13 got = lock.load();
  EXPECT_EQ(std::memcmp(got.bytes, v.bytes, 13), 0);
}

// With the allocation guard compiled in, an allocation here would abort the test binary.
TEST(Seqlock, StoreAndLoadDoNotAllocate) {
  Seqlock<ArmState> lock;
  double sum = 0.0;
  {
    const rcs::rt::ScopedRtFlag rt;
    ArmState s;
    for (int i = 0; i < 10000; ++i) {
      s.stamp_ns = i;
      lock.store(s);
      sum += static_cast<double>(lock.load().stamp_ns);
    }
  }
  EXPECT_DOUBLE_EQ(sum, 9999.0 * 10000.0 / 2.0);
}

TEST(Seqlock, ReaderNeverSeesATornArmState) {
  Seqlock<ArmState> lock;
  std::atomic<bool> done{false};
  std::thread writer([&] {
    ArmState s;
    for (int i = 1; i <= 200'000; ++i) {
      const double v = static_cast<double>(i);
      s.q.fill(v);
      s.qd.fill(-v);
      s.tau.fill(2.0 * v);
      s.stamp_ns = i;
      lock.store(s);
    }
    done.store(true, std::memory_order_release);
  });
  bool consistent = true;
  std::int64_t last = 0;
  while (!done.load(std::memory_order_acquire)) {
    const ArmState s = lock.load();
    const auto v = static_cast<double>(s.stamp_ns);
    for (std::size_t j = 0; j < 6; ++j) {
      consistent = consistent && s.q[j] == v && s.qd[j] == -v && s.tau[j] == 2.0 * v;
    }
    consistent = consistent && s.stamp_ns >= last;
    last = s.stamp_ns;
  }
  writer.join();
  EXPECT_TRUE(consistent);
  EXPECT_EQ(lock.load().stamp_ns, 200'000);
}

// Quick variant of the 10^8-operation stress (bench/lockfree/run_stress.sh).
TEST(SeqlockStress, OrderAndIntegrityThreeReaders) {
  const rcs::stress::Report r = rcs::stress::stress_seqlock(500'000, 3);
  EXPECT_TRUE(r.ok) << r.error;
  EXPECT_GT(r.reads, 0U);
}

}  // namespace
