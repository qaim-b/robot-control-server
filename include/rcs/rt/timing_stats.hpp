// Allocation-free timing statistics for the RT loop.
//
// LatencyHistogram is a fixed-bucket, log-linear histogram (the HdrHistogram idea):
//   - values 0..31 ns get one bucket each;
//   - every power-of-two range [2^e, 2^(e+1)) above that is split into 32 equal sub-buckets.
// So any recorded value is known to within 1/32 (3.1 %) of itself, from nanoseconds to the 68.7 s
// ceiling, using 1024 buckets (8 KiB). record() is O(1): one bit_width, a shift and a few relaxed
// atomic stores. No allocation, no lock, no syscall.
//
// Concurrency: single writer (the RT thread), any number of readers. Counters are
// std::atomic<uint64_t> written with relaxed load+store (no read-modify-write is needed with one
// writer, so there is no `lock` prefix on x86), and read with relaxed loads. A snapshot taken
// while the writer runs is not a single instant (bucket sums and count may differ by a few
// samples), but it is never a data race; percentile() uses the bucket sum for consistency.
#pragma once

#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace rcs::rt {

struct HistogramSnapshot;

class LatencyHistogram {
 public:
  static constexpr unsigned kSubBucketBits = 5;
  static constexpr std::uint64_t kSubBuckets = std::uint64_t{1} << kSubBucketBits;  // 32
  /// Values >= 2^kMaxBits ns (~68.7 s) are counted in the last bucket (max is still exact).
  static constexpr unsigned kMaxBits = 36;
  static constexpr std::size_t kBucketCount = (kMaxBits - kSubBucketBits + 1) * kSubBuckets;

  /// Bucket holding value `ns`. Buckets are contiguous and ordered by value.
  [[nodiscard]] static constexpr std::size_t bucket_index(std::uint64_t ns) noexcept {
    if (ns < kSubBuckets) {
      return static_cast<std::size_t>(ns);
    }
    if (ns >= (std::uint64_t{1} << kMaxBits)) {
      return kBucketCount - 1;
    }
    const auto exponent = static_cast<unsigned>(std::bit_width(ns)) - 1U;  // floor(log2 ns) >= 5
    const unsigned shift = exponent - kSubBucketBits;
    const std::uint64_t sub = (ns >> shift) - kSubBuckets;  // 0..31
    return static_cast<std::size_t>((exponent - kSubBucketBits + 1U) * kSubBuckets + sub);
  }

  /// Smallest value that maps to bucket `index`.
  [[nodiscard]] static constexpr std::uint64_t bucket_lower(std::size_t index) noexcept {
    if (index < kSubBuckets) {
      return index;
    }
    const std::uint64_t exponent = index / kSubBuckets + kSubBucketBits - 1U;
    const std::uint64_t sub = index % kSubBuckets;
    return (kSubBuckets + sub) << (exponent - kSubBucketBits);
  }

  /// One past the largest value that maps to bucket `index`.
  [[nodiscard]] static constexpr std::uint64_t bucket_upper(std::size_t index) noexcept {
    if (index < kSubBuckets) {
      return index + 1U;
    }
    const std::uint64_t exponent = index / kSubBuckets + kSubBucketBits - 1U;
    return bucket_lower(index) + (std::uint64_t{1} << (exponent - kSubBucketBits));
  }

  /// Records one sample in nanoseconds; negative values count as 0. RT-safe. Single writer only.
  void record(std::int64_t ns) noexcept {
    const std::uint64_t value = ns < 0 ? 0U : static_cast<std::uint64_t>(ns);
    bump(buckets_[bucket_index(value)], 1U);
    bump(count_, 1U);
    bump(sum_, value);
    if (value > max_.load(std::memory_order_relaxed)) {
      max_.store(value, std::memory_order_relaxed);
    }
    if (value < min_.load(std::memory_order_relaxed)) {
      min_.store(value, std::memory_order_relaxed);
    }
  }

  /// Clears all counters. Must not run concurrently with record().
  void reset() noexcept;

  /// Copies the counters (any thread). Not RT-critical: ~8 KiB of relaxed loads.
  [[nodiscard]] HistogramSnapshot snapshot() const noexcept;

  [[nodiscard]] std::uint64_t count() const noexcept {
    return count_.load(std::memory_order_relaxed);
  }

 private:
  static void bump(std::atomic<std::uint64_t>& counter, std::uint64_t delta) noexcept {
    counter.store(counter.load(std::memory_order_relaxed) + delta, std::memory_order_relaxed);
  }

  std::array<std::atomic<std::uint64_t>, kBucketCount> buckets_{};
  std::atomic<std::uint64_t> count_{0};
  std::atomic<std::uint64_t> sum_{0};
  std::atomic<std::uint64_t> min_{std::numeric_limits<std::uint64_t>::max()};
  std::atomic<std::uint64_t> max_{0};
};

/// Plain copy of a LatencyHistogram, safe to inspect at leisure.
struct HistogramSnapshot {
  std::array<std::uint64_t, LatencyHistogram::kBucketCount> buckets{};
  std::uint64_t count{0};
  std::uint64_t sum_ns{0};
  std::uint64_t min_ns{0};  ///< exact; 0 when empty
  std::uint64_t max_ns{0};  ///< exact

  /// Value at quantile q in [0, 1]: the largest value of the bucket that holds the
  /// ceil(q * N)-th smallest sample, capped at the exact maximum. It never under-reports, and it
  /// over-reports by less than 1/32 of the value. Returns 0 when empty.
  [[nodiscard]] std::uint64_t percentile(double q) const noexcept;
  [[nodiscard]] double mean_ns() const noexcept;
  /// Sum of the bucket counts (equals `count` unless the snapshot raced with the writer).
  [[nodiscard]] std::uint64_t total() const noexcept;
};

/// Everything the RT loop measures about itself. Written by the RT thread only.
struct TimingStats {
  /// Actual wake-up time minus scheduled wake-up time (clock_nanosleep TIMER_ABSTIME), post
  /// warm-up.
  LatencyHistogram wakeup_latency;
  /// Time from wake-up to the end of the cycle body, post warm-up.
  LatencyHistogram loop_duration;
  /// Completed cycles, including warm-up.
  std::atomic<std::uint64_t> cycles{0};
  /// Cycles whose body finished after the next cycle's deadline (warm-up included).
  std::atomic<std::uint64_t> overruns{0};
  /// Period boundaries skipped to get back on schedule after overruns.
  std::atomic<std::uint64_t> missed_periods{0};
  /// Page faults taken by the RT thread since the end of warm-up (getrusage(RUSAGE_THREAD)).
  /// -1 until warm-up has finished. Updated periodically and at loop exit.
  std::atomic<std::int64_t> minor_faults_after_warmup{-1};
  std::atomic<std::int64_t> major_faults_after_warmup{-1};
};

}  // namespace rcs::rt
