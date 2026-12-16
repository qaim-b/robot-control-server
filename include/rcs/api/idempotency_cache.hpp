// Bounded reply cache that makes retries idempotent.
//
// Key: (client identity, request id). Value: hash of the request bytes + the encoded reply.
// A retry (same key, same bytes) gets the cached reply and is not executed again.
//
// Bounds (documented in docs/protocol.md):
//   - at most `capacity` entries; inserting into a full cache evicts the least recently used;
//   - an entry expires `ttl` after it was inserted, whether or not it was used.
// Memory is therefore at most capacity * (identity <= 255 B + reply + ~100 B overhead).
//
// Not thread-safe: owned and used by the API thread only.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <list>
#include <string>
#include <string_view>
#include <unordered_map>

#include "rcs/api/codec.hpp"

namespace rcs::api {

class IdempotencyCache {
 public:
  using Clock = std::chrono::steady_clock;

  struct Config {
    std::size_t capacity = 4096;
    std::chrono::milliseconds ttl{60'000};
  };

  struct Entry {
    std::uint64_t request_hash = 0;
    ErrorCode code = ErrorCode::kOk;  // code of the cached reply (for stats)
    Bytes reply;
  };

  explicit IdempotencyCache(Config config);

  // Live entry for the key, or nullptr. Expired entries are erased on lookup. A hit makes the
  // entry most recently used. The pointer is valid until the next insert().
  const Entry* find(std::string_view identity, std::uint64_t id, Clock::time_point now);

  // Insert or overwrite. Evicts expired entries from the LRU end, then the LRU entry if full.
  void insert(std::string_view identity, std::uint64_t id, std::uint64_t request_hash,
              ErrorCode code, const Bytes& reply, Clock::time_point now);

  std::size_t size() const noexcept { return map_.size(); }
  std::size_t capacity() const noexcept { return config_.capacity; }
  std::uint64_t evictions() const noexcept { return evictions_; }  // capacity evictions
  std::uint64_t expirations() const noexcept { return expirations_; }

 private:
  struct Node {
    std::string key;
    Clock::time_point inserted;
    Entry entry;
  };
  using List = std::list<Node>;  // front = most recently used

  static void make_key(std::string& key, std::string_view identity, std::uint64_t id);
  void erase(List::iterator it);

  Config config_;
  List lru_;
  std::unordered_map<std::string_view, List::iterator> map_;  // views into Node::key
  std::string scratch_key_;
  std::uint64_t evictions_ = 0;
  std::uint64_t expirations_ = 0;
};

}  // namespace rcs::api
