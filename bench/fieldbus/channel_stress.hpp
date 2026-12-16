// Torn-read stress for one process-image channel (ShmSeqlock<FeedbackMsg>), shared by the
// tests (tests/fieldbus) and rcs_fieldbus_stress (two threads, or two processes).
//
// The writer stores messages 1..N. Every word of message n is derived from n (splitmix64), and
// the message is sealed with its checksum. A reader checks every successful load three ways:
//   - checksum_ok(): the checksum matches the words (catches a mix of two messages);
//   - consistent:    every word equals the value derived from the message's own heartbeat
//                    (catches a mix even if the checksum happened to match);
//   - monotonic:     the heartbeat never goes backwards for this reader.
// Any failure means the seqlock let a torn or stale message through.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>

#include "rcs/fieldbus/process_image.hpp"
#include "rcs/lockfree/cache_line.hpp"

namespace rcs::bench {

using fieldbus::FeedbackMsg;
using FeedbackChannel = fieldbus::ShmSeqlock<FeedbackMsg>;

inline constexpr std::size_t kStressWords = offsetof(FeedbackMsg, checksum) / 8;

[[nodiscard]] inline std::uint64_t splitmix64(std::uint64_t x) noexcept {
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30U)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27U)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31U);
}

/// Message n: word 0 = n (the heartbeat), word 1 = a non-zero session, the rest derived from n.
[[nodiscard]] inline FeedbackMsg stress_message(std::uint64_t n) noexcept {
  std::uint64_t words[kStressWords];
  words[0] = n;
  for (std::size_t k = 1; k < kStressWords; ++k) {
    words[k] = splitmix64(n * kStressWords + k);
  }
  words[1] |= 1U;  // session is never 0
  FeedbackMsg msg{};
  std::memcpy(&msg, words, sizeof words);
  fieldbus::seal(msg);
  return msg;
}

[[nodiscard]] inline bool stress_consistent(const FeedbackMsg& msg) noexcept {
  const FeedbackMsg expected = stress_message(msg.heartbeat);
  return std::memcmp(&expected, &msg, sizeof msg) == 0;
}

struct StressReadResult {
  std::uint64_t loads{0};            ///< successful loads
  std::uint64_t failed_attempts{0};  ///< attempts that overlapped a write (retried)
  std::uint64_t checksum_errors{0};
  std::uint64_t inconsistent{0};
  std::uint64_t backwards{0};
  std::uint64_t distinct{0};  ///< distinct heartbeats seen
  std::uint64_t last{0};      ///< last heartbeat seen
  bool timed_out{false};

  [[nodiscard]] bool ok() const noexcept {
    return checksum_errors == 0 && inconsistent == 0 && backwards == 0 && !timed_out;
  }
};

/// Stores messages 1..n as fast as possible.
inline void stress_write(FeedbackChannel& channel, std::uint64_t n) noexcept {
  for (std::uint64_t i = 1; i <= n; ++i) {
    channel.store(stress_message(i));
  }
}

/// Loads until it has seen message n (the writer's last), or `timeout` passes.
inline StressReadResult stress_read(const FeedbackChannel& channel, std::uint64_t n,
                                    std::chrono::nanoseconds timeout) noexcept {
  StressReadResult r;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  std::uint32_t polls = 0;
  while (r.last != n) {
    FeedbackMsg msg;
    if (!channel.try_load(msg)) {
      ++r.failed_attempts;
      lockfree::cpu_relax();
    } else if (msg.session != 0) {  // session 0: nothing written yet
      ++r.loads;
      if (!fieldbus::checksum_ok(msg)) {
        ++r.checksum_errors;
      } else if (!stress_consistent(msg)) {
        ++r.inconsistent;
      } else {
        if (msg.heartbeat < r.last) {
          ++r.backwards;
        } else if (msg.heartbeat > r.last) {
          ++r.distinct;
          r.last = msg.heartbeat;
        }
      }
    }
    if (++polls % 4096 == 0 && std::chrono::steady_clock::now() > deadline) {
      r.timed_out = true;
      break;
    }
  }
  return r;
}

}  // namespace rcs::bench
