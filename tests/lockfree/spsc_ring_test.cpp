#include "rcs/lockfree/spsc_ring.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "rcs/rt/alloc_guard.hpp"
#include "stress.hpp"

namespace {

using rcs::lockfree::SpscRing;

TEST(SpscRing, CapacityMustBeAPowerOfTwo) {
  for (const std::size_t bad : {0UL, 1UL, 3UL, 6UL, 1000UL}) {
    EXPECT_THROW(SpscRing<int>{bad}, std::invalid_argument) << bad;
  }
  EXPECT_EQ(SpscRing<int>(2).capacity(), 2U);
  EXPECT_EQ(SpscRing<int>(1024).capacity(), 1024U);
}

TEST(SpscRing, IndicesSitOnSeparateCacheLines) {
  EXPECT_GE(alignof(SpscRing<int>), rcs::lockfree::kCacheLineSize);
  EXPECT_GE(sizeof(SpscRing<int>), 5 * rcs::lockfree::kCacheLineSize);
}

TEST(SpscRing, FifoOrderFullAndEmpty) {
  SpscRing<int> ring(8);
  int out = -1;
  EXPECT_FALSE(ring.try_pop(out));
  EXPECT_TRUE(ring.empty_approx());
  for (int i = 0; i < 8; ++i) {
    EXPECT_TRUE(ring.try_push(i));
  }
  EXPECT_FALSE(ring.try_push(99));  // all 8 slots usable, the 9th push fails
  EXPECT_EQ(ring.size_approx(), 8U);
  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(ring.try_pop(out));
    EXPECT_EQ(out, i);
  }
  EXPECT_FALSE(ring.try_pop(out));
  EXPECT_EQ(out, 7);  // unchanged by the failed pop
}

TEST(SpscRing, WrapsAroundManyTimes) {
  SpscRing<std::uint64_t> ring(4);
  std::uint64_t next_in = 0;
  std::uint64_t next_out = 0;
  for (int round = 0; round < 10000; ++round) {
    const int burst = round % 5;  // 0..4 items, so the ring is sometimes exactly full
    for (int i = 0; i < burst; ++i) {
      ASSERT_TRUE(ring.try_push(next_in++));
    }
    std::uint64_t v = 0;
    while (ring.try_pop(v)) {
      ASSERT_EQ(v, next_out++);
    }
  }
  EXPECT_EQ(next_in, next_out);
}

TEST(SpscRing, FrontAndPopFrontGiveZeroCopyAccess) {
  SpscRing<std::string> ring(4);
  EXPECT_EQ(ring.front(), nullptr);
  ring.try_push(std::string("first"));
  ring.try_push(std::string("second"));
  std::string* head = ring.front();
  ASSERT_NE(head, nullptr);
  EXPECT_EQ(*head, "first");
  EXPECT_EQ(ring.front(), head);  // still there until pop_front()
  ring.pop_front();
  ASSERT_NE(ring.front(), nullptr);
  EXPECT_EQ(*ring.front(), "second");
}

TEST(SpscRing, MoveOnlyTypes) {
  SpscRing<std::unique_ptr<int>> ring(2);
  EXPECT_TRUE(ring.try_push(std::make_unique<int>(7)));
  auto value = ring.try_pop();
  ASSERT_TRUE(value.has_value());
  ASSERT_NE(*value, nullptr);
  EXPECT_EQ(**value, 7);
  EXPECT_FALSE(ring.try_pop().has_value());
}

TEST(SpscRing, FailedPushLeavesValueUntouched) {
  SpscRing<std::unique_ptr<int>> ring(2);
  ring.try_push(std::make_unique<int>(1));
  ring.try_push(std::make_unique<int>(2));
  auto keep = std::make_unique<int>(3);
  EXPECT_FALSE(ring.try_push(std::move(keep)));
  ASSERT_NE(keep, nullptr);  // not moved from
  EXPECT_EQ(*keep, 3);
}

// With the allocation guard compiled in, any allocation here would abort the test binary.
TEST(SpscRing, PushAndPopDoNotAllocate) {
  SpscRing<rcs::stress::Item> ring(256);
  std::uint64_t checked = 0;
  {
    const rcs::rt::ScopedRtFlag rt;
    rcs::stress::Item item;
    for (std::uint64_t i = 0; i < 10000; ++i) {
      ring.try_push(rcs::stress::make_item(i));
      if (ring.try_pop(item) && rcs::stress::item_matches(item, i)) {
        ++checked;
      }
    }
  }
  EXPECT_EQ(checked, 10000U);
}

// Quick variants of the 10^8-operation stress (bench/lockfree/run_stress.sh).
TEST(SpscRingStress, OrderAndIntegrityOneMillionItems) {
  const rcs::stress::Report r = rcs::stress::stress_spsc(1'000'000, 64);
  EXPECT_TRUE(r.ok) << r.error;
  EXPECT_EQ(r.operations, 1'000'000U);
}

TEST(SpscRingStress, CapacityTwoMaximisesFullEmptyTransitions) {
  const rcs::stress::Report r = rcs::stress::stress_spsc(200'000, 2);
  EXPECT_TRUE(r.ok) << r.error;
  EXPECT_EQ(r.operations, 200'000U);
}

TEST(SpscRingStress, NonTrivialPayloadUnderConcurrency) {
  SpscRing<std::string> ring(16);
  constexpr int kItems = 100'000;
  std::thread producer([&] {
    for (int i = 0; i < kItems; ++i) {
      std::string s = std::to_string(i) + std::string(40, 'x');  // heap-allocated, not SSO
      while (!ring.try_push(std::move(s))) {
        rcs::lockfree::cpu_relax();
      }
    }
  });
  bool ok = true;
  std::string out;
  for (int i = 0; i < kItems; ++i) {
    while (!ring.try_pop(out)) {
      rcs::lockfree::cpu_relax();
    }
    ok = ok && out == std::to_string(i) + std::string(40, 'x');
  }
  producer.join();
  EXPECT_TRUE(ok);
}

}  // namespace
