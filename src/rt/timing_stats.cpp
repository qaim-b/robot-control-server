#include "rcs/rt/timing_stats.hpp"

#include <algorithm>
#include <cmath>

namespace rcs::rt {

void LatencyHistogram::reset() noexcept {
  for (auto& bucket : buckets_) {
    bucket.store(0, std::memory_order_relaxed);
  }
  count_.store(0, std::memory_order_relaxed);
  sum_.store(0, std::memory_order_relaxed);
  min_.store(std::numeric_limits<std::uint64_t>::max(), std::memory_order_relaxed);
  max_.store(0, std::memory_order_relaxed);
}

HistogramSnapshot LatencyHistogram::snapshot() const noexcept {
  HistogramSnapshot snap;
  for (std::size_t i = 0; i < kBucketCount; ++i) {
    snap.buckets[i] = buckets_[i].load(std::memory_order_relaxed);
  }
  snap.count = count_.load(std::memory_order_relaxed);
  snap.sum_ns = sum_.load(std::memory_order_relaxed);
  const std::uint64_t min = min_.load(std::memory_order_relaxed);
  snap.min_ns = snap.count == 0 ? 0U : min;
  snap.max_ns = max_.load(std::memory_order_relaxed);
  return snap;
}

std::uint64_t HistogramSnapshot::total() const noexcept {
  std::uint64_t sum = 0;
  for (const std::uint64_t b : buckets) {
    sum += b;
  }
  return sum;
}

std::uint64_t HistogramSnapshot::percentile(double q) const noexcept {
  const std::uint64_t n = total();
  if (n == 0) {
    return 0;
  }
  q = std::clamp(q, 0.0, 1.0);
  auto rank = static_cast<std::uint64_t>(std::ceil(q * static_cast<double>(n)));
  rank = std::clamp<std::uint64_t>(rank, 1U, n);
  std::uint64_t seen = 0;
  for (std::size_t i = 0; i < buckets.size(); ++i) {
    seen += buckets[i];
    if (seen >= rank) {
      if (i + 1 == buckets.size()) {
        return max_ns;  // overflow bucket: unbounded above, the exact max is the best answer
      }
      const std::uint64_t bucket_max = LatencyHistogram::bucket_upper(i) - 1U;
      // Cap at the exact max, but never below the bucket's own floor (guards a racy snapshot).
      return std::min(bucket_max, std::max(max_ns, LatencyHistogram::bucket_lower(i)));
    }
  }
  return max_ns;
}

double HistogramSnapshot::mean_ns() const noexcept {
  return count == 0 ? 0.0 : static_cast<double>(sum_ns) / static_cast<double>(count);
}

}  // namespace rcs::rt
