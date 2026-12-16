// Bounded LRU + TTL reply cache.
#include <gtest/gtest.h>

#include "rcs/api/idempotency_cache.hpp"

namespace rcs::api {
namespace {

using Clock = IdempotencyCache::Clock;
using std::chrono::milliseconds;

Bytes reply(std::uint8_t tag) {
  return Bytes{tag, tag, tag};
}

TEST(IdempotencyCache, FindsWhatWasInserted) {
  IdempotencyCache c({8, milliseconds{1000}});
  const auto t = Clock::now();
  EXPECT_EQ(c.find("alice", 1, t), nullptr);
  c.insert("alice", 1, 0xabc, ErrorCode::kOk, reply(1), t);
  const auto* e = c.find("alice", 1, t);
  ASSERT_NE(e, nullptr);
  EXPECT_EQ(e->reply, reply(1));
  EXPECT_EQ(e->request_hash, 0xabcU);
  EXPECT_EQ(e->code, ErrorCode::kOk);
}

TEST(IdempotencyCache, KeyIsIdentityPlusId) {
  IdempotencyCache c({8, milliseconds{1000}});
  const auto t = Clock::now();
  c.insert("alice", 1, 1, ErrorCode::kOk, reply(1), t);
  EXPECT_EQ(c.find("bob", 1, t), nullptr);    // same id, other client
  EXPECT_EQ(c.find("alice", 2, t), nullptr);  // same client, other id
  // Identities that are prefixes of each other must not collide.
  c.insert("ab", 0x63, 2, ErrorCode::kOk, reply(2), t);
  EXPECT_EQ(c.find("a", 0x63, t), nullptr);
  // Binary identities (ZeroMQ's auto-generated ids start with a zero byte).
  const std::string bin("\0\x01\x02", 3);
  c.insert(bin, 5, 3, ErrorCode::kOk, reply(3), t);
  ASSERT_NE(c.find(bin, 5, t), nullptr);
  EXPECT_EQ(c.find(std::string("\0\x01", 2), 5, t), nullptr);
}

TEST(IdempotencyCache, EntriesExpireAfterTtlFromInsertion) {
  IdempotencyCache c({8, milliseconds{100}});
  const auto t0 = Clock::now();
  c.insert("a", 1, 1, ErrorCode::kOk, reply(1), t0);
  EXPECT_NE(c.find("a", 1, t0 + milliseconds{99}), nullptr);
  EXPECT_EQ(c.find("a", 1, t0 + milliseconds{100}), nullptr);
  EXPECT_EQ(c.size(), 0U);  // expired entry erased on lookup
  EXPECT_EQ(c.expirations(), 1U);
}

TEST(IdempotencyCache, CapacityIsAHardBoundAndEvictsLeastRecentlyUsed) {
  IdempotencyCache c({3, milliseconds{60'000}});
  const auto t = Clock::now();
  c.insert("a", 1, 1, ErrorCode::kOk, reply(1), t);
  c.insert("a", 2, 2, ErrorCode::kOk, reply(2), t);
  c.insert("a", 3, 3, ErrorCode::kOk, reply(3), t);
  ASSERT_NE(c.find("a", 1, t), nullptr);  // 1 is now most recently used; 2 is the LRU
  c.insert("a", 4, 4, ErrorCode::kOk, reply(4), t);
  EXPECT_EQ(c.size(), 3U);
  EXPECT_EQ(c.evictions(), 1U);
  EXPECT_EQ(c.find("a", 2, t), nullptr);
  EXPECT_NE(c.find("a", 1, t), nullptr);
  EXPECT_NE(c.find("a", 3, t), nullptr);
  EXPECT_NE(c.find("a", 4, t), nullptr);

  for (std::uint64_t i = 10; i < 10'000; ++i) c.insert("a", i, i, ErrorCode::kOk, reply(5), t);
  EXPECT_EQ(c.size(), 3U);
}

TEST(IdempotencyCache, ExpiredEntriesAreReclaimedBeforeEvictingLiveOnes) {
  IdempotencyCache c({2, milliseconds{100}});
  const auto t0 = Clock::now();
  c.insert("a", 1, 1, ErrorCode::kOk, reply(1), t0);
  c.insert("a", 2, 2, ErrorCode::kOk, reply(2), t0 + milliseconds{90});
  c.insert("a", 3, 3, ErrorCode::kOk, reply(3), t0 + milliseconds{150});  // 1 expired by now
  EXPECT_EQ(c.expirations(), 1U);
  EXPECT_EQ(c.evictions(), 0U);
  EXPECT_NE(c.find("a", 2, t0 + milliseconds{150}), nullptr);
}

TEST(IdempotencyCache, ReinsertOverwrites) {
  IdempotencyCache c({4, milliseconds{1000}});
  const auto t = Clock::now();
  c.insert("a", 1, 1, ErrorCode::kOk, reply(1), t);
  c.insert("a", 1, 2, ErrorCode::kRejected, reply(2), t);
  EXPECT_EQ(c.size(), 1U);
  EXPECT_EQ(c.find("a", 1, t)->code, ErrorCode::kRejected);
}

}  // namespace
}  // namespace rcs::api
