// Seqlock: one writer, many readers, for small trivially-copyable snapshots (robot state).
//
// The writer never waits: store() is wait-free and allocation-free, so the RT thread can publish
// its state every cycle. Readers never write shared memory, so any number of them cost the
// writer nothing. A reader that overlaps a write notices it (the sequence number changed or is
// odd) and retries.
//
// The C++ memory-model problem, and how this solves it:
//   A textbook seqlock copies the payload with memcpy while the writer may be writing it. That
//   is a data race on non-atomic memory, which is undefined behaviour in C++ even though the torn
//   copy is thrown away (and TSan reports it). Here the payload is stored as an array of
//   std::atomic<uint64_t> words, and both sides copy it word by word with *relaxed* atomic
//   loads/stores. Relaxed accesses cannot race, so there is no UB; on x86-64 and AArch64 they
//   compile to the same plain loads/stores memcpy would use. The ordering the algorithm needs
//   comes from the sequence counter plus two fences (Boehm, "Can Seqlocks Get Along With
//   Programming Language Memory Models?", MSPC 2012):
//
//   writer                                   reader
//   (W1) s = seq.load(relaxed)               (R1) s1 = seq.load(acquire); retry if odd
//   (W2) seq.store(s + 1, relaxed)   odd     (R2) words[i] = data[i].load(relaxed)
//   (W3) atomic_thread_fence(release)        (R3) atomic_thread_fence(acquire)
//   (W4) data[i].store(w[i], relaxed)        (R4) s2 = seq.load(relaxed)
//   (W5) seq.store(s + 2, release)   even         accept only if s1 == s2
//
//   - R1 acquire / W5 release: a reader that sees the even value 2k sees all data of write k.
//   - If any R2 load reads a value from a *later* write k+1, then fence W3 synchronizes with
//     fence R3 (fence-fence synchronization through that data word). So W2 (the odd store
//     2k+1) happens-before R4, and R4 must read >= 2k+1, which is != s1. The torn copy is
//     always detected.
//   - Using `seq.load(acquire)` for R4 instead of the fence would be a bug: acquire stops later
//     accesses moving *up* past R4, but not the R2 loads moving *down* past it.
// See docs/notes/M2-lock-free.md for the line-by-line explanation.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "rcs/lockfree/cache_line.hpp"

namespace rcs::lockfree {

template <typename T>
class Seqlock {
  static_assert(std::is_trivially_copyable_v<T>, "Seqlock copies T as raw bytes");
  static_assert(std::is_default_constructible_v<T>);
  static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

 public:
  static constexpr std::size_t kWords =
      (sizeof(T) + sizeof(std::uint64_t) - 1) / sizeof(std::uint64_t);

  Seqlock() noexcept : Seqlock(T{}) {}

  explicit Seqlock(const T& initial) noexcept {
    const Words words = to_words(initial);
    for (std::size_t i = 0; i < kWords; ++i) {
      data_[i].store(words[i], std::memory_order_relaxed);
    }
  }

  Seqlock(const Seqlock&) = delete;
  Seqlock& operator=(const Seqlock&) = delete;
  Seqlock(Seqlock&&) = delete;
  Seqlock& operator=(Seqlock&&) = delete;
  ~Seqlock() = default;

  /// Publishes a new value. Single writer only. Wait-free, no allocation: RT-safe.
  void store(const T& value) noexcept {
    const Words words = to_words(value);
    // (W1) relaxed: only the writer modifies seq_.
    const std::uint64_t seq = seq_.load(std::memory_order_relaxed);
    // (W2) odd = write in progress.
    seq_.store(seq + 1U, std::memory_order_relaxed);
    // (W3) release fence: the odd store (W2) is ordered before every data store (W4) for any
    // reader that observes one of those data stores and then executes an acquire fence (R3).
    std::atomic_thread_fence(std::memory_order_release);
    // (W4) relaxed data stores: atomic, so a concurrent reader is not a data race.
    for (std::size_t i = 0; i < kWords; ++i) {
      data_[i].store(words[i], std::memory_order_relaxed);
    }
    // (W5) release: even = stable; publishes the data stores (W4) to readers that acquire it (R1).
    seq_.store(seq + 2U, std::memory_order_release);
  }

  /// One read attempt. Returns false if it overlapped a write (out is then unchanged).
  /// On success, `*version` (if given) is the even sequence number of the snapshot:
  /// version / 2 stores had completed when it was taken.
  bool try_load(T& out, std::uint64_t* version = nullptr) const noexcept {
    // (R1) acquire: pairs with (W5); seeing an even value 2k makes write k's data visible.
    const std::uint64_t before = seq_.load(std::memory_order_acquire);
    if ((before & 1U) != 0) {
      return false;  // a write is in progress
    }
    Words words;
    // (R2) relaxed data loads: cannot move above R1 (acquire), cannot race (atomic).
    for (std::size_t i = 0; i < kWords; ++i) {
      words[i] = data_[i].load(std::memory_order_relaxed);
    }
    // (R3) acquire fence: keeps the R2 loads before the R4 load, and synchronizes with (W3) if
    // any R2 load saw data from a newer write.
    std::atomic_thread_fence(std::memory_order_acquire);
    // (R4) relaxed: the fence above already provides the ordering.
    const std::uint64_t after = seq_.load(std::memory_order_relaxed);
    if (before != after) {
      return false;  // a write started (or finished) while we were copying
    }
    // T is trivially copyable, so byte-copying into it is well defined (void* tells gcc so).
    std::memcpy(static_cast<void*>(&out), words.data(), sizeof(T));
    if (version != nullptr) {
      *version = before;
    }
    return true;
  }

  /// Reads a consistent snapshot, retrying while writes overlap. Lock-free for readers.
  [[nodiscard]] T load(std::uint64_t* version = nullptr) const noexcept {
    T out{};
    while (!try_load(out, version)) {
      cpu_relax();
    }
    return out;
  }

  /// Current sequence number: even when no write is in progress; completed writes = value / 2.
  [[nodiscard]] std::uint64_t version() const noexcept {
    return seq_.load(std::memory_order_acquire);
  }

 private:
  using Words = std::array<std::uint64_t, kWords>;

  static Words to_words(const T& value) noexcept {
    Words words{};  // zero the padding bytes of the last word
    std::memcpy(words.data(), &value, sizeof(T));
    return words;
  }

  // The sequence counter shares a line with the first payload words: a reader needs both, and
  // only one thread (the writer) ever writes either, so there is nothing to separate.
  alignas(kCacheLineSize) std::atomic<std::uint64_t> seq_{0};
  std::array<std::atomic<std::uint64_t>, kWords> data_{};
};

}  // namespace rcs::lockfree
