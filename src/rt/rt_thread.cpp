#include "rcs/rt/rt_thread.hpp"

#include <alloca.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

#include "rcs/common/log.hpp"
#include "rcs/rt/alloc_guard.hpp"
#include "rcs/rt/clock.hpp"
#include "sanitizers.hpp"

namespace rcs::rt {
namespace {

constexpr std::size_t kStackGuardMargin = 64U * 1024U;

std::string errno_text(int err) {
  return std::generic_category().message(err);
}

// Touches `bytes` of stack below the current frame, one write per page, so that the pages are
// mapped (and, after mlockall, locked) before the loop needs them.
[[gnu::noinline]] std::size_t prefault_stack(std::size_t bytes) noexcept {
  if (bytes == 0) {
    return 0;
  }
  auto* stack = static_cast<volatile unsigned char*>(alloca(bytes));
  const auto page = static_cast<std::size_t>(sysconf(_SC_PAGESIZE));
  for (std::size_t offset = 0; offset < bytes; offset += page) {
    stack[offset] = 0;
  }
  stack[bytes - 1] = 0;
  return bytes;
}

struct FaultCount {
  std::int64_t minor{0};
  std::int64_t major{0};
};

// Page faults taken by the calling thread so far. One syscall, no allocation.
FaultCount thread_faults() noexcept {
  rusage usage{};
  if (getrusage(RUSAGE_THREAD, &usage) != 0) {
    return {};
  }
  return {usage.ru_minflt, usage.ru_majflt};
}

void publish_faults(TimingStats& stats, const FaultCount& baseline) noexcept {
  const FaultCount now = thread_faults();
  stats.minor_faults_after_warmup.store(now.minor - baseline.minor, std::memory_order_relaxed);
  stats.major_faults_after_warmup.store(now.major - baseline.major, std::memory_order_relaxed);
}

// Single-writer counter increment: relaxed load + store, no locked read-modify-write.
template <typename T>
void add(std::atomic<T>& counter, T delta) noexcept {
  counter.store(counter.load(std::memory_order_relaxed) + delta, std::memory_order_relaxed);
}

void log_setup(const RtConfig& config, const RtSetupReport& report) {
  const char* name = config.name.c_str();
  if (report.pin_requested && !report.pinned) {
    log::warn("rt[%s]: cannot pin to CPU %d (%s); the thread may migrate between CPUs", name,
              config.cpu, errno_text(report.affinity_error).c_str());
  }
  if (report.sched_requested && !report.sched_fifo) {
    log::warn(
        "rt[%s]: SCHED_FIFO priority %d unavailable (%s); falling back to SCHED_OTHER, "
        "timing is best-effort (needs CAP_SYS_NICE or RLIMIT_RTPRIO >= %d)",
        name, config.priority, errno_text(report.sched_error).c_str(), config.priority);
  }
  if (report.lock_requested && !report.memory_locked) {
    log::warn(
        "rt[%s]: mlockall failed (%s); page faults may add latency (needs CAP_IPC_LOCK or a "
        "large enough RLIMIT_MEMLOCK)",
        name, errno_text(report.mlock_error).c_str());
  }
  log::info(
      "rt[%s]: period %lld ns, %s, cpu %s, memory %s, %zu KiB stack prefaulted, alloc guard %s",
      name, static_cast<long long>(config.period.count()),
      report.sched_fifo ? ("SCHED_FIFO " + std::to_string(report.priority)).c_str() : "SCHED_OTHER",
      report.pinned ? std::to_string(report.cpu).c_str() : "any",
      report.memory_locked ? "locked" : "not locked", report.stack_prefaulted_bytes / 1024U,
      report.alloc_guard_armed ? "armed" : "off");
}

}  // namespace

RtThread::RtThread(RtConfig config, CycleFn on_cycle)
    : config_(std::move(config)), on_cycle_(std::move(on_cycle)) {
  if (!on_cycle_) {
    throw std::invalid_argument("RtThread: cycle callback is empty");
  }
  if (config_.period.count() <= 0) {
    throw std::invalid_argument("RtThread: period must be positive");
  }
  const int max_priority = sched_get_priority_max(SCHED_FIFO);
  if (config_.priority < 0 || config_.priority > max_priority) {
    throw std::invalid_argument("RtThread: priority must be in [0, " +
                                std::to_string(max_priority) + "]");
  }
  if (config_.cpu < -1) {
    throw std::invalid_argument("RtThread: cpu must be -1 (no pinning) or a CPU index");
  }
  const auto min_stack = static_cast<std::size_t>(sysconf(_SC_THREAD_STACK_MIN));
  if (config_.stack_size < std::max(min_stack, kStackGuardMargin)) {
    throw std::invalid_argument("RtThread: stack_size too small");
  }
}

RtThread::~RtThread() {
  request_stop();
  join();
}

RtSetupReport RtThread::start() {
  if (started_) {
    throw std::logic_error("RtThread::start called twice");
  }
  pthread_attr_t attr;
  pthread_attr_init(&attr);
  pthread_attr_setstacksize(&attr, config_.stack_size);
  running_.store(true, std::memory_order_release);
  const int rc = pthread_create(&thread_, &attr, &RtThread::entry, this);
  pthread_attr_destroy(&attr);
  if (rc != 0) {
    running_.store(false, std::memory_order_release);
    throw std::system_error(rc, std::generic_category(), "RtThread: pthread_create");
  }
  started_ = true;

  // Wait for the thread to finish its setup. acquire pairs with the release store in entry(),
  // which makes report_ visible here.
  setup_state_.wait(kPending, std::memory_order_acquire);
  const RtSetupReport report = report_;
  log_setup(config_, report);

  if (setup_state_.load(std::memory_order_acquire) == kRejected) {
    join();
    throw std::runtime_error("RtThread: require_rt is set but RT settings could not be applied");
  }
  return report;
}

void RtThread::request_stop() noexcept {
  stop_requested_.store(true, std::memory_order_relaxed);
}

void RtThread::join() {
  if (started_ && !joined_) {
    pthread_join(thread_, nullptr);
    joined_ = true;
  }
}

void* RtThread::entry(void* self) noexcept {
  auto* rt = static_cast<RtThread*>(self);
  rt->report_ = rt->apply_rt_settings();
  const bool rejected = rt->config_.require_rt && !rt->report_.fully_applied();
  rt->setup_state_.store(rejected ? kRejected : kReady, std::memory_order_release);
  rt->setup_state_.notify_all();
  if (!rejected) {
    rt->loop();
  }
  rt->running_.store(false, std::memory_order_release);
  return nullptr;
}

RtSetupReport RtThread::apply_rt_settings() noexcept {
  RtSetupReport report;
  const pthread_t self = pthread_self();

  char name[16] = {};
  std::strncpy(name, config_.name.c_str(), sizeof name - 1);
  pthread_setname_np(self, name);

  // 1. CPU affinity first, so the stack pages below are faulted in on the CPU we will run on.
  if (config_.cpu >= 0) {
    report.pin_requested = true;
    report.cpu = config_.cpu;
    if (config_.cpu >= CPU_SETSIZE) {
      report.affinity_error = EINVAL;
    } else {
      cpu_set_t set;
      CPU_ZERO(&set);
      CPU_SET(static_cast<std::size_t>(config_.cpu), &set);
      report.affinity_error = pthread_setaffinity_np(self, sizeof set, &set);
      report.pinned = report.affinity_error == 0;
    }
  }

  // 2. SCHED_FIFO: a runnable FIFO thread preempts every SCHED_OTHER thread on its CPU.
  if (config_.priority > 0) {
    report.sched_requested = true;
    sched_param param{};
    param.sched_priority = config_.priority;
    report.sched_error = pthread_setschedparam(self, SCHED_FIFO, &param);
    report.sched_fifo = report.sched_error == 0;
    report.priority = report.sched_fifo ? config_.priority : 0;
  }

  // 3. Lock all current and future pages in RAM: no page faults to disk, no lazy zero-fill later.
  if (config_.lock_memory) {
    report.lock_requested = true;
    if (RCS_SANITIZER_ALLOCATOR) {
      // ASan/TSan intercept mlockall and return 0 without locking anything; report the truth.
      report.mlock_error = ENOTSUP;
    } else if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
      report.memory_locked = true;
    } else {
      report.mlock_error = errno;
    }
  }

  // 4. Fault in the stack the loop will use (leaving a margin for the guard page and this frame).
  const std::size_t usable = config_.stack_size - kStackGuardMargin;
  report.stack_prefaulted_bytes = prefault_stack(std::min(config_.stack_prefault, usable));

  report.alloc_guard_armed = alloc_guard_compiled_in();
  return report;
}

void RtThread::loop() noexcept {
  const std::int64_t period = config_.period.count();
  const std::uint64_t warmup = config_.warmup_cycles;
  const std::uint64_t max_cycles = config_.max_cycles;
  const std::uint64_t fault_every = config_.fault_sample_every;

  FaultCount baseline = thread_faults();
  if (warmup == 0) {
    publish_faults(stats_, baseline);
  }

  const ScopedRtFlag rt_flag;  // from here on, any heap allocation on this thread aborts
  std::int64_t next = now_ns() + period;
  std::uint64_t cycle = 0;
  bool previous_overran = false;

  while (!stop_requested_.load(std::memory_order_relaxed)) {
    const timespec deadline = to_timespec(next);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr) == EINTR) {
    }
    const std::int64_t wake = now_ns();
    const CycleResult result = on_cycle_(CycleInfo{cycle, next, wake, period, previous_overran});
    const std::int64_t end = now_ns();

    if (cycle >= warmup) {
      stats_.wakeup_latency.record(wake - next);
      stats_.loop_duration.record(end - wake);
    }

    next += period;
    previous_overran = end > next;
    if (previous_overran) {
      // Overrun: the body finished after the next deadline. Skip the periods we already missed
      // instead of running back-to-back catch-up cycles.
      const std::int64_t skipped = (end - next) / period + 1;
      next += skipped * period;
      add(stats_.overruns, std::uint64_t{1});
      add(stats_.missed_periods, static_cast<std::uint64_t>(skipped));
    }

    ++cycle;
    stats_.cycles.store(cycle, std::memory_order_relaxed);
    if (cycle == warmup) {
      baseline = thread_faults();
      publish_faults(stats_, baseline);
    } else if (cycle > warmup && fault_every != 0 && (cycle - warmup) % fault_every == 0) {
      publish_faults(stats_, baseline);
    }

    if (result == CycleResult::kStop || (max_cycles != 0 && cycle >= max_cycles)) {
      break;
    }
  }

  if (cycle >= warmup) {
    publish_faults(stats_, baseline);
  }
}

}  // namespace rcs::rt
