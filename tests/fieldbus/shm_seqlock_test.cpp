// ShmSeqlock: single-thread behaviour, writer-crash recovery, and the torn-read stress across
// threads (run under ThreadSanitizer in the tsan preset). The two-process variant is
// bench.fieldbus.stress_processes_quick (rcs_fieldbus_stress --mode processes).
#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

#include "channel_stress.hpp"
#include "rcs/fieldbus/process_image.hpp"
#include "rcs/fieldbus/shared_memory.hpp"
#include "shm_test_util.hpp"

namespace {

using namespace std::chrono_literals;
using rcs::bench::stress_message;
using rcs::bench::stress_read;
using rcs::bench::stress_write;
using rcs::bench::StressReadResult;
using rcs::fieldbus::FeedbackMsg;
using rcs::fieldbus::ImageMapping;
using rcs::testing::ShmNameGuard;
using rcs::testing::unique_shm_name;

#if defined(__SANITIZE_THREAD__)
constexpr bool kTsan = true;
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
constexpr bool kTsan = true;
#else
constexpr bool kTsan = false;
#endif
#else
constexpr bool kTsan = false;
#endif

// 10^6 messages normally; TSan's instrumentation makes every atomic ~50x slower.
constexpr std::uint64_t kStressMessages = kTsan ? 200'000 : 1'000'000;

TEST(ShmSeqlock, StoreThenLoadRoundTripsAndAdvancesTheVersionByTwo) {
  const ShmNameGuard guard(unique_shm_name("sl"));
  const ImageMapping map = ImageMapping::create_or_reuse(guard.name());
  auto& channel = map.image().feedback;
  EXPECT_EQ(channel.version(), 0U);
  const FeedbackMsg msg = stress_message(5);
  channel.store(msg);
  EXPECT_EQ(channel.version(), 2U);
  FeedbackMsg got{};
  std::uint64_t version = 0;
  ASSERT_TRUE(channel.try_load(got, &version));
  EXPECT_EQ(version, 2U);
  EXPECT_EQ(std::memcmp(&got, &msg, sizeof msg), 0);
}

TEST(ShmSeqlock, AWriterThatDiedMidWriteBlocksReadersUntilTheNextWriterStores) {
  const ShmNameGuard guard(unique_shm_name("crash"));
  const ImageMapping map = ImageMapping::create_or_reuse(guard.name());
  auto& channel = map.image().feedback;
  channel.store(stress_message(1));  // seq = 2

  // Simulate a writer killed between W2 and W5: odd sequence, half of the words overwritten.
  const FeedbackMsg next = stress_message(2);
  std::uint64_t words[sizeof(FeedbackMsg) / 8];
  std::memcpy(words, &next, sizeof next);
  channel.seq.store(3);
  for (std::size_t i = 0; i < 10; ++i) {
    channel.data[i].store(words[i]);
  }

  FeedbackMsg got{};
  std::uint32_t failed = 0;
  EXPECT_FALSE(channel.load_bounded(got, 4, &failed)) << "a torn message must never be read";
  EXPECT_EQ(failed, 4U);

  // A new writer takes over: its first store completes the interrupted write.
  channel.store(stress_message(3));
  EXPECT_EQ(channel.version(), 4U) << "odd 3 -> even 4, not 5";
  ASSERT_TRUE(channel.try_load(got));
  EXPECT_EQ(got.heartbeat, 3U);
  EXPECT_TRUE(rcs::bench::stress_consistent(got));
}

TEST(ShmSeqlock, LoadBoundedAlwaysMakesAtLeastOneAttempt) {
  const ShmNameGuard guard(unique_shm_name("bounded"));
  const ImageMapping map = ImageMapping::create_or_reuse(guard.name());
  map.image().feedback.store(stress_message(9));
  FeedbackMsg got{};
  std::uint32_t failed = 7;
  EXPECT_TRUE(map.image().feedback.load_bounded(got, 0, &failed));
  EXPECT_EQ(failed, 0U);
  EXPECT_EQ(got.heartbeat, 9U);
}

// One writer, two readers, one mapping: every access is visible to TSan.
TEST(ShmSeqlockStress, NoTornReadAcrossThreadsOnOneMapping) {
  const ShmNameGuard guard(unique_shm_name("stress1"));
  const ImageMapping map = ImageMapping::create_or_reuse(guard.name());
  auto& channel = map.image().feedback;

  std::vector<StressReadResult> results(2);
  std::vector<std::thread> readers;
  for (auto& result : results) {
    readers.emplace_back(
        [&channel, &result] { result = stress_read(channel, kStressMessages, 120s); });
  }
  std::thread writer([&channel] { stress_write(channel, kStressMessages); });
  writer.join();
  for (auto& r : readers) {
    r.join();
  }
  for (const auto& r : results) {
    EXPECT_TRUE(r.ok()) << "checksum_errors=" << r.checksum_errors
                        << " inconsistent=" << r.inconsistent << " backwards=" << r.backwards
                        << " timed_out=" << r.timed_out;
    EXPECT_EQ(r.last, kStressMessages);
    EXPECT_GT(r.distinct, 0U);
  }
  RecordProperty("messages", std::to_string(kStressMessages));
  RecordProperty("reader0_loads", std::to_string(results[0].loads));
  RecordProperty("reader0_retries", std::to_string(results[0].failed_attempts));
}

// Writer and reader use two different mappings of the same object, as two processes would:
// the atomics are address-free, so the protocol still holds (TSan cannot relate the two
// addresses; the checksum and consistency checks do the work here).
TEST(ShmSeqlockStress, NoTornReadAcrossTwoMappingsOfOneObject) {
  const ShmNameGuard guard(unique_shm_name("stress2"));
  const ImageMapping writer_map = ImageMapping::create_or_reuse(guard.name());
  const ImageMapping reader_map = ImageMapping::attach(guard.name(), 100ms);
  ASSERT_NE(&writer_map.image(), &reader_map.image());

  StressReadResult result;
  std::thread reader(
      [&] { result = stress_read(reader_map.image().feedback, kStressMessages, 120s); });
  std::thread writer([&] { stress_write(writer_map.image().feedback, kStressMessages); });
  writer.join();
  reader.join();
  EXPECT_TRUE(result.ok()) << "checksum_errors=" << result.checksum_errors
                           << " inconsistent=" << result.inconsistent
                           << " backwards=" << result.backwards;
  EXPECT_EQ(result.last, kStressMessages);
}

}  // namespace
