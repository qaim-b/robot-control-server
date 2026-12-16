// RtThread: a periodic real-time loop on its own pthread.
//
// Setup, on the new thread, before the first cycle:
//   1. pthread name;  2. CPU pinning (pthread_setaffinity_np);  3. SCHED_FIFO at the configured
//   priority (pthread_setschedparam);  4. mlockall(MCL_CURRENT | MCL_FUTURE);  5. stack prefault.
// Each step that fails is recorded in RtSetupReport. start() then logs a warning per failed step
// from the *calling* thread, so the RT thread itself never does I/O. Unless require_rt is set,
// the loop runs anyway in best-effort mode; this is what happens in CI and in containers without
// CAP_SYS_NICE.
//
// Loop, with the allocation guard armed (ScopedRtFlag):
//   next = now + period
//   repeat:
//     clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next)    // absolute: no drift accumulates
//     wake = now;  body(cycle, next, wake);  end = now
//     record wake-next (wake-up latency) and end-wake (loop duration) after warm-up
//     next += period; if end > next: overrun, skip whole periods until next > end
// The cycle callback must be RT-safe: no allocation (it aborts in guard builds), no locks, no
// I/O, bounded time, no exceptions.
#pragma once

#include <pthread.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

#include "rcs/rt/timing_stats.hpp"

namespace rcs::rt {

struct RtConfig {
  /// Loop period. 1 ms = 1 kHz.
  std::chrono::nanoseconds period{std::chrono::milliseconds(1)};
  /// SCHED_FIFO priority 1..99. 0 keeps the thread on SCHED_OTHER (no RT request).
  int priority{80};
  /// CPU to pin the thread to; -1 leaves affinity alone.
  int cpu{-1};
  /// mlockall(MCL_CURRENT | MCL_FUTURE): process-wide, keeps every page resident.
  bool lock_memory{true};
  /// pthread stack size for the RT thread.
  std::size_t stack_size{2U * 1024U * 1024U};
  /// Bytes of stack touched before the loop so the loop never faults on stack growth.
  std::size_t stack_prefault{256U * 1024U};
  /// Cycles excluded from the histograms; the page-fault baseline is taken after them.
  std::uint64_t warmup_cycles{100};
  /// Stop after this many cycles (warm-up included). 0 = run until stopped.
  std::uint64_t max_cycles{0};
  /// Refresh the page-fault counters every N cycles after warm-up (0 = only at loop exit).
  std::uint64_t fault_sample_every{1000};
  /// true: start() throws instead of falling back when any requested RT setting fails.
  bool require_rt{false};
  /// Thread name (pthread_setname_np, truncated to 15 characters).
  std::string name{"rcs_rt"};
};

/// What setup actually achieved. `*_requested` mirror the config; the rest are outcomes.
struct RtSetupReport {
  bool sched_requested{false};
  bool sched_fifo{false};  ///< thread runs SCHED_FIFO at `priority`
  int priority{0};
  int sched_error{0};  ///< errno-style code from pthread_setschedparam

  bool pin_requested{false};
  bool pinned{false};
  int cpu{-1};
  int affinity_error{0};

  bool lock_requested{false};
  bool memory_locked{false};
  int mlock_error{0};

  std::size_t stack_prefaulted_bytes{0};
  bool alloc_guard_armed{false};  ///< allocations in the loop abort (RCS_ALLOC_GUARD builds)

  /// Every requested setting was applied.
  [[nodiscard]] bool fully_applied() const noexcept {
    return (!sched_requested || sched_fifo) && (!pin_requested || pinned) &&
           (!lock_requested || memory_locked);
  }
};

/// Passed to the cycle callback.
struct CycleInfo {
  std::uint64_t cycle;        ///< 0-based cycle index
  std::int64_t scheduled_ns;  ///< intended wake-up time (CLOCK_MONOTONIC)
  std::int64_t wake_ns;       ///< actual wake-up time
  std::int64_t period_ns;
  /// The previous cycle overran (its body ended after this cycle's original deadline, so whole
  /// periods were skipped). The safety layer counts consecutive overruns from this (M6).
  bool previous_overran{false};
};

enum class CycleResult { kContinue, kStop };

class RtThread {
 public:
  using CycleFn = std::function<CycleResult(const CycleInfo&)>;

  /// Validates the config (throws std::invalid_argument). Does not start the thread.
  RtThread(RtConfig config, CycleFn on_cycle);
  /// Requests stop and joins.
  ~RtThread();

  RtThread(const RtThread&) = delete;
  RtThread& operator=(const RtThread&) = delete;
  RtThread(RtThread&&) = delete;
  RtThread& operator=(RtThread&&) = delete;

  /// Creates the thread, waits until it has applied its RT settings, logs a warning for each
  /// setting that fell back, and returns the report. The loop is running when this returns.
  /// Throws std::system_error if the thread cannot be created, std::runtime_error if
  /// config.require_rt is set and a setting failed (the loop then never runs), and
  /// std::logic_error if called twice.
  RtSetupReport start();

  /// Asks the loop to exit after the current cycle. Lock-free, async-signal-safe, any thread.
  void request_stop() noexcept;

  /// Waits for the loop to exit. Safe to call more than once.
  void join();

  /// True between start() and loop exit.
  [[nodiscard]] bool running() const noexcept { return running_.load(std::memory_order_acquire); }

  [[nodiscard]] const TimingStats& stats() const noexcept { return stats_; }
  [[nodiscard]] const RtConfig& config() const noexcept { return config_; }

 private:
  static void* entry(void* self) noexcept;
  RtSetupReport apply_rt_settings() noexcept;
  void loop() noexcept;

  enum SetupState : int { kPending = 0, kReady = 1, kRejected = 2 };

  RtConfig config_;
  CycleFn on_cycle_;
  TimingStats stats_;
  RtSetupReport report_;  // written by the RT thread before setup_state_ is published
  std::atomic<int> setup_state_{kPending};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  pthread_t thread_{};
  bool started_{false};
  bool joined_{false};
};

}  // namespace rcs::rt
