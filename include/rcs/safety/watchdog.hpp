// Heartbeat watchdog: a monotonic deadline that the RT loop checks every cycle.
//
// The commanding client (M4: the API thread, on every message from that client; today: tests
// and the demo client in rcs_server) calls beat(). While the watchdog is armed, the RT loop
// calls expired(now) once per cycle. It expires when
//
//     now - max(last_beat, armed_at) > timeout
//
// i.e. the deadline is the later of "last heartbeat + timeout" and "arming time + timeout". The
// arming term gives a client a full timeout window from the start of a motion, whatever its
// heartbeat history. All times are CLOCK_MONOTONIC nanoseconds: wall-clock jumps cannot fire or
// mask it.
//
// Threads: beat()/beat_at() from any thread (lock-free, an atomic max). arm(), disarm() and
// expired() belong to the RT thread. last_beat_ns() and age_ns() may be read from anywhere.
#pragma once

#include <atomic>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "rcs/rt/clock.hpp"

namespace rcs::safety {

class HeartbeatWatchdog {
 public:
  static constexpr std::int64_t kNever = std::numeric_limits<std::int64_t>::min();

  explicit HeartbeatWatchdog(std::int64_t timeout_ns) : timeout_ns_(timeout_ns) {
    if (timeout_ns <= 0) {
      throw std::invalid_argument("HeartbeatWatchdog: timeout must be positive");
    }
  }

  // --- client side (any thread) ---------------------------------------------------------------
  void beat() noexcept { beat_at(rt::now_ns()); }

  /// Records a heartbeat at `now_ns`. The stored time never moves backwards, so several client
  /// threads may beat concurrently.
  void beat_at(std::int64_t now_ns) noexcept {
    std::int64_t seen = last_beat_.load(std::memory_order_relaxed);
    while (seen < now_ns &&
           !last_beat_.compare_exchange_weak(seen, now_ns, std::memory_order_relaxed)) {
    }
  }

  // --- RT side ----------------------------------------------------------------------------------
  /// Starts supervision at `now_ns` (the start of a supervised phase, e.g. a motion request).
  void arm(std::int64_t now_ns) noexcept {
    armed_ = true;
    armed_at_ = now_ns;
  }
  void disarm() noexcept { armed_ = false; }
  [[nodiscard]] bool armed() const noexcept { return armed_; }

  /// The absolute deadline; kNever when disarmed.
  [[nodiscard]] std::int64_t deadline_ns() const noexcept {
    if (!armed_) {
      return kNever;
    }
    const std::int64_t beat = last_beat_.load(std::memory_order_relaxed);
    return (beat > armed_at_ ? beat : armed_at_) + timeout_ns_;
  }

  /// True when armed and the deadline has passed. RT-safe: two loads and a compare.
  [[nodiscard]] bool expired(std::int64_t now_ns) const noexcept {
    return armed_ && now_ns > deadline_ns();
  }

  // --- observers (any thread) -------------------------------------------------------------------
  /// Time of the latest heartbeat, or kNever.
  [[nodiscard]] std::int64_t last_beat_ns() const noexcept {
    return last_beat_.load(std::memory_order_relaxed);
  }
  /// now - last heartbeat, or -1 if there has never been one.
  [[nodiscard]] std::int64_t age_ns(std::int64_t now_ns) const noexcept {
    const std::int64_t beat = last_beat_ns();
    return beat == kNever ? -1 : now_ns - beat;
  }
  [[nodiscard]] std::int64_t timeout_ns() const noexcept { return timeout_ns_; }

 private:
  const std::int64_t timeout_ns_;
  // Relaxed is enough: the heartbeat time is the only data passed between the threads, and
  // the RT loop needs only *a* recent value, not ordering with other memory.
  std::atomic<std::int64_t> last_beat_{kNever};
  // RT thread only.
  bool armed_{false};
  std::int64_t armed_at_{0};
};

}  // namespace rcs::safety
