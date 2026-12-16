#include "rcs/api/idempotency_cache.hpp"

#include <cstring>

namespace rcs::api {

IdempotencyCache::IdempotencyCache(Config config) : config_(config) {
  if (config_.capacity == 0) config_.capacity = 1;
  map_.reserve(config_.capacity);
}

void IdempotencyCache::make_key(std::string& key, std::string_view identity, std::uint64_t id) {
  // identity bytes followed by the 8 bytes of the id. The routing id is at most 255 bytes, so the
  // key is unambiguous for a given identity length; identities of different lengths cannot
  // collide because the id suffix has a fixed width.
  key.assign(identity.data(), identity.size());
  char raw[sizeof id];
  std::memcpy(raw, &id, sizeof id);
  key.append(raw, sizeof raw);
}

void IdempotencyCache::erase(List::iterator it) {
  map_.erase(std::string_view(it->key));
  lru_.erase(it);
}

const IdempotencyCache::Entry* IdempotencyCache::find(std::string_view identity, std::uint64_t id,
                                                      Clock::time_point now) {
  make_key(scratch_key_, identity, id);
  const auto found = map_.find(std::string_view(scratch_key_));
  if (found == map_.end()) return nullptr;
  const auto it = found->second;
  if (now - it->inserted >= config_.ttl) {
    erase(it);
    ++expirations_;
    return nullptr;
  }
  lru_.splice(lru_.begin(), lru_, it);  // most recently used; iterators stay valid
  return &it->entry;
}

void IdempotencyCache::insert(std::string_view identity, std::uint64_t id,
                              std::uint64_t request_hash, ErrorCode code, const Bytes& reply,
                              Clock::time_point now) {
  make_key(scratch_key_, identity, id);
  if (const auto found = map_.find(std::string_view(scratch_key_)); found != map_.end()) {
    erase(found->second);
  }
  // Expired entries at the cold end go first, then the LRU entry if still full.
  while (!lru_.empty() && now - lru_.back().inserted >= config_.ttl) {
    erase(std::prev(lru_.end()));
    ++expirations_;
  }
  while (lru_.size() >= config_.capacity) {
    erase(std::prev(lru_.end()));
    ++evictions_;
  }
  lru_.push_front(Node{scratch_key_, now, Entry{request_hash, code, reply}});
  map_.emplace(std::string_view(lru_.front().key), lru_.begin());
}

}  // namespace rcs::api
