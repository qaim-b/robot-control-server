// Monotonic time helpers used by the RT loop. All values are nanoseconds on CLOCK_MONOTONIC.
#pragma once

#include <cstdint>
#include <ctime>

namespace rcs::rt {

inline constexpr std::int64_t kNsPerSec = 1'000'000'000;
inline constexpr std::int64_t kNsPerUs = 1'000;

/// CLOCK_MONOTONIC in nanoseconds. Served by the vDSO (no syscall, no allocation): RT-safe.
[[nodiscard]] inline std::int64_t now_ns() noexcept {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * kNsPerSec + ts.tv_nsec;
}

/// Converts a non-negative nanosecond count to a timespec for clock_nanosleep.
[[nodiscard]] constexpr timespec to_timespec(std::int64_t ns) noexcept {
  timespec ts{};
  ts.tv_sec = static_cast<time_t>(ns / kNsPerSec);
  ts.tv_nsec = static_cast<long>(ns % kNsPerSec);
  return ts;
}

[[nodiscard]] constexpr std::int64_t to_ns(const timespec& ts) noexcept {
  return static_cast<std::int64_t>(ts.tv_sec) * kNsPerSec + ts.tv_nsec;
}

}  // namespace rcs::rt
