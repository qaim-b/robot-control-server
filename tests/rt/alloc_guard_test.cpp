// The allocation guard must abort on any heap allocation from an RT-flagged thread, and must
// stay silent everywhere else.
#include "rcs/rt/alloc_guard.hpp"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rcs/rt/rt_thread.hpp"

namespace {

using rcs::rt::ScopedRtFlag;

// Keeps the optimiser from proving an allocation unused and deleting it.
void escape(const void* p) {
  __asm__ __volatile__("" : : "g"(p) : "memory");
}

// Called through volatile pointers so the compiler cannot elide malloc/free pairs.
void* (*volatile g_malloc)(std::size_t) = &std::malloc;
void (*volatile g_free)(void*) = &std::free;

constexpr const char* kGuardMessage = "rcs alloc guard: .* on a real-time thread";

TEST(AllocGuard, FlagIsScopedAndNests) {
  const bool before = rcs::rt::thread_rt_flag();
  bool inside = false;
  bool nested = false;
  bool after_nested = false;
  {
    const ScopedRtFlag outer;
    inside = rcs::rt::thread_rt_flag();
    {
      const ScopedRtFlag inner;
      nested = rcs::rt::thread_rt_flag();
    }
    after_nested = rcs::rt::thread_rt_flag();
  }
  EXPECT_FALSE(before);
  EXPECT_TRUE(inside);
  EXPECT_TRUE(nested);
  EXPECT_TRUE(after_nested);
  EXPECT_FALSE(rcs::rt::thread_rt_flag());
}

TEST(AllocGuard, OtherThreadsMayAllocateWhileOneIsFlagged) {
  std::atomic<int> phase{0};
  bool worker_flag = true;
  std::thread worker([&] {
    while (phase.load() != 1) {
    }
    worker_flag = rcs::rt::thread_rt_flag();
    std::vector<int> allowed(1000, 7);  // not an RT thread: fine
    escape(allowed.data());
    phase.store(2);
  });
  {
    const ScopedRtFlag rt;  // only this thread is RT
    phase.store(1);
    while (phase.load() != 2) {
    }
  }
  worker.join();
  EXPECT_FALSE(worker_flag);
}

TEST(AllocGuard, AllocationOutsideRtIsAllowed) {
  auto p = std::make_unique<std::array<int, 64>>();
  escape(p.get());
  std::string long_string(1000, 'x');
  escape(long_string.data());
  SUCCEED();
}

TEST(AllocGuard, StackOnlyWorkIsAllowedOnRtThread) {
  std::array<double, 36> m{};
  {
    const ScopedRtFlag rt;
    for (std::size_t i = 0; i < m.size(); ++i) {
      m[i] = static_cast<double>(i) * 0.5;
    }
    escape(m.data());
    std::unique_ptr<int> empty;  // destroying an empty unique_ptr frees nothing
  }
  EXPECT_DOUBLE_EQ(m[35], 17.5);
}

class AllocGuardDeathTest : public testing::Test {
 protected:
  void SetUp() override {
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    if (!rcs::rt::alloc_guard_compiled_in()) {
      GTEST_SKIP() << "allocation guard not compiled into this build (RCS_ALLOC_GUARD=OFF)";
    }
  }
};

TEST_F(AllocGuardDeathTest, OperatorNewAborts) {
  EXPECT_DEATH(
      {
        const ScopedRtFlag rt;
        auto* p = new int(42);
        escape(p);
        delete p;
      },
      kGuardMessage);
}

TEST_F(AllocGuardDeathTest, MallocAborts) {
  EXPECT_DEATH(
      {
        const ScopedRtFlag rt;
        void* p = g_malloc(64);
        escape(p);
        g_free(p);
      },
      "rcs alloc guard: malloc\\(64 bytes\\) on a real-time thread");
}

TEST_F(AllocGuardDeathTest, FreeAborts) {
  void* p = g_malloc(32);
  escape(p);
  EXPECT_DEATH(
      {
        const ScopedRtFlag rt;
        g_free(p);
      },
      "rcs alloc guard: free\\(0 bytes\\) on a real-time thread");
  g_free(p);
}

TEST_F(AllocGuardDeathTest, VectorGrowthAborts) {
  std::vector<int> v;
  EXPECT_DEATH(
      {
        const ScopedRtFlag rt;
        v.push_back(1);
        escape(v.data());
      },
      kGuardMessage);
}

// End to end: an allocation inside an RtThread cycle callback kills the process.
TEST_F(AllocGuardDeathTest, AllocationInsideRtLoopAborts) {
  EXPECT_DEATH(
      {
        rcs::rt::RtConfig config;
        config.priority = 0;
        config.lock_memory = false;
        config.max_cycles = 10;
        rcs::rt::RtThread rt(config, [](const rcs::rt::CycleInfo&) {
          std::vector<int> scratch(16);  // the bug the guard exists to catch
          escape(scratch.data());
          return rcs::rt::CycleResult::kContinue;
        });
        rt.start();
        rt.join();
      },
      kGuardMessage);
}

}  // namespace
