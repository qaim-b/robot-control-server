#include "rcs/rt/timing_stats.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <random>
#include <thread>
#include <vector>

#include "rcs/rt/alloc_guard.hpp"

namespace {

using rcs::rt::HistogramSnapshot;
using rcs::rt::LatencyHistogram;

TEST(LatencyHistogram, BucketsAreContiguousAndOrdered) {
  EXPECT_EQ(LatencyHistogram::kBucketCount, 1024U);
  EXPECT_EQ(LatencyHistogram::bucket_lower(0), 0U);
  for (std::size_t i = 0; i + 1 < LatencyHistogram::kBucketCount; ++i) {
    ASSERT_EQ(LatencyHistogram::bucket_upper(i), LatencyHistogram::bucket_lower(i + 1)) << i;
    ASSERT_LT(LatencyHistogram::bucket_lower(i), LatencyHistogram::bucket_upper(i)) << i;
  }
  EXPECT_EQ(LatencyHistogram::bucket_upper(LatencyHistogram::kBucketCount - 1),
            std::uint64_t{1} << LatencyHistogram::kMaxBits);
}

TEST(LatencyHistogram, EveryValueLandsInsideItsBucket) {
  std::vector<std::uint64_t> values;
  for (std::uint64_t v = 0; v < 20000; ++v) {
    values.push_back(v);
  }
  for (unsigned e = 5; e < LatencyHistogram::kMaxBits; ++e) {
    const std::uint64_t p = std::uint64_t{1} << e;
    values.insert(values.end(), {p - 1, p, p + 1});
  }
  std::mt19937_64 rng(42);
  std::uniform_int_distribution<std::uint64_t> dist(0, (std::uint64_t{1} << 36) - 1);
  for (int i = 0; i < 100000; ++i) {
    values.push_back(dist(rng));
  }
  for (const std::uint64_t v : values) {
    const std::size_t idx = LatencyHistogram::bucket_index(v);
    ASSERT_LT(idx, LatencyHistogram::kBucketCount);
    ASSERT_LE(LatencyHistogram::bucket_lower(idx), v) << v;
    ASSERT_LT(v, LatencyHistogram::bucket_upper(idx)) << v;
  }
}

TEST(LatencyHistogram, BucketWidthIsAtMostOneThirtySecondOfValue) {
  for (std::size_t i = LatencyHistogram::kSubBuckets; i < LatencyHistogram::kBucketCount; ++i) {
    const auto lower = static_cast<double>(LatencyHistogram::bucket_lower(i));
    const auto width =
        static_cast<double>(LatencyHistogram::bucket_upper(i) - LatencyHistogram::bucket_lower(i));
    ASSERT_LE(width / lower, 1.0 / 32.0) << i;
  }
}

TEST(LatencyHistogram, ClampsNegativeAndHugeValues) {
  LatencyHistogram h;
  h.record(-5);
  h.record(std::int64_t{1} << 40);
  const HistogramSnapshot s = h.snapshot();
  EXPECT_EQ(s.count, 2U);
  EXPECT_EQ(s.buckets[0], 1U);
  EXPECT_EQ(s.buckets[LatencyHistogram::kBucketCount - 1], 1U);
  EXPECT_EQ(s.min_ns, 0U);
  EXPECT_EQ(s.max_ns, std::uint64_t{1} << 40);  // max stays exact beyond the last bucket
  EXPECT_EQ(s.percentile(1.0), std::uint64_t{1} << 40);
}

TEST(LatencyHistogram, EmptySnapshotIsZero) {
  const LatencyHistogram h;
  const HistogramSnapshot s = h.snapshot();
  EXPECT_EQ(s.count, 0U);
  EXPECT_EQ(s.min_ns, 0U);
  EXPECT_EQ(s.percentile(0.5), 0U);
  EXPECT_EQ(s.mean_ns(), 0.0);
}

TEST(LatencyHistogram, UniformDistributionPercentiles) {
  LatencyHistogram h;
  for (std::int64_t v = 1; v <= 100000; ++v) {
    h.record(v);
  }
  const HistogramSnapshot s = h.snapshot();
  EXPECT_EQ(s.count, 100000U);
  EXPECT_EQ(s.min_ns, 1U);
  EXPECT_EQ(s.max_ns, 100000U);
  EXPECT_DOUBLE_EQ(s.mean_ns(), 50000.5);
  for (const double q : {0.5, 0.9, 0.99, 0.999}) {
    const double exact = q * 100000.0;
    const auto est = static_cast<double>(s.percentile(q));
    EXPECT_GE(est, exact) << q;
    EXPECT_LE(est, exact * (1.0 + 1.0 / 32.0)) << q;
  }
  EXPECT_EQ(s.percentile(1.0), 100000U);
}

TEST(LatencyHistogram, PercentileNeverUnderReportsAndErrorIsBounded) {
  std::mt19937_64 rng(7);
  std::lognormal_distribution<double> dist(10.0, 1.5);  // ~22 us median, long tail
  std::vector<std::uint64_t> samples;
  LatencyHistogram h;
  for (int i = 0; i < 200000; ++i) {
    const auto v = static_cast<std::uint64_t>(dist(rng));
    samples.push_back(v);
    h.record(static_cast<std::int64_t>(v));
  }
  std::sort(samples.begin(), samples.end());
  const HistogramSnapshot s = h.snapshot();
  for (const double q : {0.01, 0.5, 0.99, 0.999, 0.9999}) {
    const auto rank = static_cast<std::size_t>(std::ceil(q * static_cast<double>(samples.size())));
    const std::uint64_t exact = samples[rank - 1];
    const std::uint64_t est = s.percentile(q);
    EXPECT_GE(est, exact) << q;
    EXPECT_LE(static_cast<double>(est), static_cast<double>(exact) * (1.0 + 1.0 / 32.0) + 1.0) << q;
  }
}

TEST(LatencyHistogram, ResetClearsEverything) {
  LatencyHistogram h;
  h.record(123);
  h.reset();
  const HistogramSnapshot s = h.snapshot();
  EXPECT_EQ(s.count, 0U);
  EXPECT_EQ(s.total(), 0U);
  EXPECT_EQ(s.max_ns, 0U);
}

// In guard builds an allocation inside record() would abort the process.
TEST(LatencyHistogram, RecordDoesNotAllocate) {
  LatencyHistogram h;
  {
    const rcs::rt::ScopedRtFlag rt;
    for (std::int64_t v = 0; v < 100000; v += 7) {
      h.record(v);
    }
  }
  EXPECT_GT(h.count(), 0U);
}

// A reader may snapshot while the RT thread records: no data race (TSan), monotone totals.
TEST(LatencyHistogram, ConcurrentSnapshotsSeeMonotoneTotals) {
  LatencyHistogram h;
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (std::int64_t i = 0; i < 200000; ++i) {
      h.record(i % 5000);
    }
    done.store(true, std::memory_order_release);
  });
  std::uint64_t last = 0;
  bool monotone = true;
  while (!done.load(std::memory_order_acquire)) {
    const std::uint64_t total = h.snapshot().total();
    monotone = monotone && total >= last;
    last = total;
  }
  writer.join();
  EXPECT_TRUE(monotone);
  EXPECT_EQ(h.snapshot().total(), 200000U);
}

}  // namespace
