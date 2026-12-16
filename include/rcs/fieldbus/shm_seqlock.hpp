// ShmSeqlock: the M2 seqlock, laid out to live in POSIX shared memory between two processes.
//
// The algorithm and every memory order are those of rcs/lockfree/seqlock.hpp (proof in
// docs/notes/M2-lock-free.md):
//
//   writer                                   reader
//   (W1) s = seq.load(relaxed)               (R1) s1 = seq.load(acquire); fail if odd
//   (W2) seq.store(s | 1, relaxed)   odd     (R2) words[i] = data[i].load(relaxed)
//   (W3) atomic_thread_fence(release)        (R3) atomic_thread_fence(acquire)
//   (W4) data[i].store(w[i], relaxed)        (R4) s2 = seq.load(relaxed)
//   (W5) seq.store((s | 1) + 1, release)          accept only if s1 == s2
//
// What is different here, and why:
//   1. Plain aggregate: no constructor, no members with their own alignment. It sits inside
//      fieldbus::ProcessImage, which one process constructs once in a zero-filled shared
//      mapping; the other process only maps it. Every field is std::atomic<uint64_t>, which is
//      lock-free and therefore address-free ([atomics.lockfree]/4): two processes that map the
//      same page at different virtual addresses still operate on one atomic object, because the
//      hardware keeps the physical cache line coherent. A lock-based std::atomic would keep its
//      lock in a per-process table and would silently stop being atomic across processes, hence
//      the static_assert below.
//   2. W2 stores `s | 1` instead of `s + 1`. If a writer process is killed between W2 and W5,
//      the sequence stays odd: from then on every read fails (correct, the words may be torn).
//      When a new writer attaches, its first store() finds the odd value, stores it again
//      (unchanged) and finishes with an even value and a complete payload. Writing `s + 1`
//      would instead make the sequence even *during* the new writer's update.
//   3. Readers bound their attempts (load_bounded): a real-time reader must never spin on a
//      writer that died with an odd sequence.
//
// One writer per channel at a time. Concurrent writers are a protocol violation that this
// structure cannot detect; ShmDriver and PlantLink refuse to attach while another writer of their
// channel is alive (command_writer_alive / feedback_writer_alive in shared_memory.hpp).
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace rcs::fieldbus {

static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
              "cross-process atomics must be lock-free (and so address-free)");

template <typename T>
struct ShmSeqlock {
  static_assert(std::is_trivially_copyable_v<T>, "the payload is copied as raw words");

  static constexpr std::size_t kWords =
      (sizeof(T) + sizeof(std::uint64_t) - 1) / sizeof(std::uint64_t);
  using Words = std::array<std::uint64_t, kWords>;

  /// Even: stable. Odd: a write is in progress (or its writer died mid-write).
  std::atomic<std::uint64_t> seq;
  std::array<std::atomic<std::uint64_t>, kWords> data;

  /// Publishes `value`. Single writer. Wait-free, no allocation, no syscall: RT-safe.
  void store(const T& value) noexcept {
    Words words{};  // zero the padding bytes of the last word
    std::memcpy(words.data(), &value, sizeof(T));
    // (W1) relaxed: the writer reads its own last store (or, right after a takeover, the dead
    // writer's last store).
    const std::uint64_t odd = seq.load(std::memory_order_relaxed) | 1U;
    // (W2) odd = write in progress. Unchanged if a dead writer already left it odd.
    seq.store(odd, std::memory_order_relaxed);
    // (W3) release fence: a reader whose R2 load sees one of the W4 stores and then executes
    // its acquire fence (R3) also sees W2, so its R4 load cannot return the old even value.
    std::atomic_thread_fence(std::memory_order_release);
    // (W4) relaxed data stores: atomic, so concurrent reads are not a data race.
    for (std::size_t i = 0; i < kWords; ++i) {
      data[i].store(words[i], std::memory_order_relaxed);
    }
    // (W5) release: even = stable; publishes W4 to a reader that acquires it in R1.
    seq.store(odd + 1U, std::memory_order_release);
  }

  /// One read attempt. False if it overlapped a write (out is then unchanged).
  bool try_load(T& out, std::uint64_t* version = nullptr) const noexcept {
    // (R1) acquire: pairs with W5; seeing 2k makes write k's data visible.
    const std::uint64_t before = seq.load(std::memory_order_acquire);
    if ((before & 1U) != 0) {
      return false;
    }
    Words words;
    // (R2) relaxed data loads: cannot move above R1, cannot race.
    for (std::size_t i = 0; i < kWords; ++i) {
      words[i] = data[i].load(std::memory_order_relaxed);
    }
    // (R3) acquire fence: keeps R2 before R4, and synchronizes with W3 of any newer write
    // whose data an R2 load saw.
    std::atomic_thread_fence(std::memory_order_acquire);
    // (R4)
    const std::uint64_t after = seq.load(std::memory_order_relaxed);
    if (before != after) {
      return false;
    }
    std::memcpy(static_cast<void*>(&out), words.data(), sizeof(T));
    if (version != nullptr) {
      *version = before;
    }
    return true;
  }

  /// Up to `attempts` read attempts (at least one). Returns false if every attempt overlapped a
  /// write or the sequence is stuck odd. `failed_attempts` (optional) receives the number of
  /// attempts that failed. Bounded time: RT-safe.
  bool load_bounded(T& out, std::uint32_t attempts,
                    std::uint32_t* failed_attempts = nullptr) const noexcept {
    std::uint32_t failed = 0;
    bool ok = false;
    const std::uint32_t n = attempts == 0 ? 1U : attempts;
    for (std::uint32_t i = 0; i < n; ++i) {
      if (try_load(out)) {
        ok = true;
        break;
      }
      ++failed;
    }
    if (failed_attempts != nullptr) {
      *failed_attempts = failed;
    }
    return ok;
  }

  /// Current sequence number (even when stable; completed writes = value / 2 since creation).
  [[nodiscard]] std::uint64_t version() const noexcept {
    return seq.load(std::memory_order_acquire);
  }
};

}  // namespace rcs::fieldbus
