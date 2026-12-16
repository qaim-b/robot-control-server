// Graceful fallback when RT privileges are missing, tested for real: a child process drops
// CAP_SYS_NICE and CAP_IPC_LOCK and lowers RLIMIT_RTPRIO / RLIMIT_MEMLOCK to 0, so SCHED_FIFO and
// mlockall genuinely fail, as they do in CI or an unprivileged container.
#include <gtest/gtest.h>
#include <linux/capability.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <stdexcept>

#include "rcs/rt/rt_thread.hpp"

namespace {

using rcs::rt::CycleResult;
using rcs::rt::RtConfig;
using rcs::rt::RtThread;

// Removes the capabilities that bypass the RT rlimits, then zeroes those rlimits.
bool drop_rt_privileges() {
  __user_cap_header_struct header{};
  header.version = _LINUX_CAPABILITY_VERSION_3;
  header.pid = 0;
  __user_cap_data_struct data[_LINUX_CAPABILITY_U32S_3] = {};
  if (syscall(SYS_capget, &header, data) != 0) {
    return false;
  }
  for (const unsigned cap : {unsigned{CAP_SYS_NICE}, unsigned{CAP_IPC_LOCK}}) {
    const unsigned mask = ~(1U << (cap % 32U));
    data[cap / 32U].effective &= mask;
    data[cap / 32U].permitted &= mask;
    data[cap / 32U].inheritable &= mask;
  }
  if (syscall(SYS_capset, &header, data) != 0) {
    return false;
  }
  const rlimit zero{0, 0};
  return setrlimit(RLIMIT_RTPRIO, &zero) == 0 && setrlimit(RLIMIT_MEMLOCK, &zero) == 0;
}

RtConfig rt_request() {
  RtConfig config;
  config.priority = 80;
  config.lock_memory = true;
  config.max_cycles = 50;
  config.warmup_cycles = 10;
  config.name = "rcs_rt_fallback";
  return config;
}

// Runs in the death-test child. Exit code says which expectation failed.
[[noreturn]] void run_without_privileges() {
  if (!drop_rt_privileges()) {
    std::_Exit(10);
  }
  RtThread rt(rt_request(), [](const rcs::rt::CycleInfo&) { return CycleResult::kContinue; });
  const rcs::rt::RtSetupReport report = rt.start();
  rt.join();
  if (report.sched_fifo || report.sched_error != EPERM) {
    std::_Exit(11);
  }
  if (report.memory_locked) {
    std::_Exit(12);
  }
  if (rt.stats().cycles.load() != 50) {
    std::_Exit(13);  // the loop must still run, best-effort
  }
  std::_Exit(0);
}

[[noreturn]] void require_rt_without_privileges() {
  if (!drop_rt_privileges()) {
    std::_Exit(10);
  }
  RtConfig config = rt_request();
  config.require_rt = true;
  RtThread rt(config, [](const rcs::rt::CycleInfo&) { return CycleResult::kContinue; });
  try {
    rt.start();
  } catch (const std::runtime_error&) {
    std::_Exit(rt.stats().cycles.load() == 0 ? 0 : 21);
  }
  std::_Exit(20);
}

TEST(RtFallbackDeathTest, RunsBestEffortAndWarnsWithoutPrivileges) {
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(run_without_privileges(), testing::ExitedWithCode(0),
              "SCHED_FIFO priority 80 unavailable \\(Operation not permitted\\).*"
              "mlockall failed");
}

TEST(RtFallbackDeathTest, RequireRtFailsWithoutPrivileges) {
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(require_rt_without_privileges(), testing::ExitedWithCode(0),
              "SCHED_FIFO priority 80 unavailable");
}

}  // namespace
