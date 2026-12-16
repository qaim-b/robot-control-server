// Bounded single-producer / single-consumer ring buffer.
//
// - Fixed capacity, a power of two, allocated once in the constructor; push and pop never
//   allocate, lock or make a syscall. Both sides are wait-free (a bounded number of steps).
// - head_ and tail_ are free-running counters (never wrapped); the slot is `index & mask_`.
//   Then empty is head == tail and full is tail - head == capacity, so all `capacity` slots are
//   usable. Unsigned overflow is well defined and, with a power-of-two capacity, still correct.
// - Each index lives on its own cache line. Each side also keeps a private *cached* copy of the
//   other side's index and reloads the shared atomic only when the cache says full/empty, so in
//   steady state a push or pop touches no cache line that the other core is writing.
// - Ordering is acquire/release only (no seq_cst); the reason for each memory_order is in the
//   comments marked (P1)..(P5), (C1)..(C5) and in docs/notes/M2-lock-free.md.
//
// Contract: exactly one thread calls the producer functions (try_push) and exactly one thread
// calls the consumer functions (try_pop, front, pop_front) at any time. The observers
// (size_approx, empty_approx) may be called from anywhere.
#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include "rcs/lockfree/cache_line.hpp"

namespace rcs::lockfree {

template <typename T>
class SpscRing {
  static_assert(std::is_default_constructible_v<T>, "slots are default-constructed up front");
  static_assert(std::is_nothrow_destructible_v<T>);
  static_assert(std::atomic<std::size_t>::is_always_lock_free);

 public:
  using value_type = T;

  /// Allocates `capacity` default-constructed slots. Throws std::invalid_argument unless
  /// capacity is a power of two >= 2.
  explicit SpscRing(std::size_t capacity)
      : mask_(checked_capacity(capacity) - 1U), slots_(std::make_unique<T[]>(capacity)) {}

  SpscRing(const SpscRing&) = delete;
  SpscRing& operator=(const SpscRing&) = delete;
  SpscRing(SpscRing&&) = delete;
  SpscRing& operator=(SpscRing&&) = delete;
  ~SpscRing() = default;

  // ----------------------------------------------------------------------------------------
  // Producer side
  // ----------------------------------------------------------------------------------------

  /// Copies/moves `value` into the ring. Returns false (and leaves `value` untouched) if full.
  template <typename U>
    requires std::is_assignable_v<T&, U&&>
  bool try_push(U&& value) noexcept(std::is_nothrow_assignable_v<T&, U&&>) {
    // (P1) relaxed: only this thread writes tail_, so it always sees its own latest value.
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    // (P2) check against the cached head first: no shared cache line touched.
    if (tail - head_cache_ == capacity()) {
      // (P3) acquire: pairs with the consumer's release in (C5). Everything the consumer did
      // before advancing head (reading the slot we are about to overwrite) happens-before our
      // write in (P4), so we never overwrite a slot that is still being read.
      head_cache_ = head_.load(std::memory_order_acquire);
      if (tail - head_cache_ == capacity()) {
        return false;
      }
    }
    // (P4) plain write: no other thread touches this slot until (P5) publishes it.
    slots_[tail & mask_] = std::forward<U>(value);
    // (P5) release: makes the slot write in (P4) visible to a consumer that acquires tail_ (C3).
    tail_.store(tail + 1U, std::memory_order_release);
    return true;
  }

  // ----------------------------------------------------------------------------------------
  // Consumer side
  // ----------------------------------------------------------------------------------------

  /// Moves the oldest element into `out`. Returns false (and leaves `out` untouched) if empty.
  bool try_pop(T& out) noexcept(std::is_nothrow_move_assignable_v<T>) {
    T* slot = front();
    if (slot == nullptr) {
      return false;
    }
    out = std::move(*slot);
    pop_front();
    return true;
  }

  /// Convenience overload; requires T to be move-constructible.
  std::optional<T> try_pop() noexcept(std::is_nothrow_move_constructible_v<T>) {
    T* slot = front();
    if (slot == nullptr) {
      return std::nullopt;
    }
    std::optional<T> out(std::move(*slot));
    pop_front();
    return out;
  }

  /// Zero-copy read: pointer to the oldest element, or nullptr if empty. The element stays
  /// valid (and owned by the ring) until pop_front().
  T* front() noexcept {
    // (C1) relaxed: only this thread writes head_.
    const std::size_t head = head_.load(std::memory_order_relaxed);
    // (C2) check against the cached tail first.
    if (head == tail_cache_) {
      // (C3) acquire: pairs with the producer's release in (P5), so the slot contents written in
      // (P4) are visible before we read them.
      tail_cache_ = tail_.load(std::memory_order_acquire);
      if (head == tail_cache_) {
        return nullptr;
      }
    }
    // (C4) plain read of a slot the producer has published and will not touch until (C5).
    return &slots_[head & mask_];
  }

  /// Releases the element returned by front(). Precondition: front() returned non-null.
  void pop_front() noexcept {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    // (C5) release: our reads of the slot (C4) happen-before the producer's next write to it,
    // because the producer acquires head_ in (P3) before reusing the slot.
    head_.store(head + 1U, std::memory_order_release);
  }

  // ----------------------------------------------------------------------------------------
  // Observers (any thread; approximate while both sides are running)
  // ----------------------------------------------------------------------------------------

  [[nodiscard]] std::size_t capacity() const noexcept { return mask_ + 1U; }

  [[nodiscard]] std::size_t size_approx() const noexcept {
    // head first, then tail: tail can only have grown since, so the difference is >= 0.
    const std::size_t head = head_.load(std::memory_order_acquire);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    return std::min(tail - head, capacity());
  }

  [[nodiscard]] bool empty_approx() const noexcept { return size_approx() == 0; }

 private:
  static std::size_t checked_capacity(std::size_t capacity) {
    if (capacity < 2 || (capacity & (capacity - 1U)) != 0) {
      throw std::invalid_argument("SpscRing: capacity must be a power of two >= 2");
    }
    return capacity;
  }

  // Consumer-written index and the consumer's private copy of tail_.
  alignas(kCacheLineSize) std::atomic<std::size_t> head_{0};
  alignas(kCacheLineSize) std::size_t tail_cache_{0};
  // Producer-written index and the producer's private copy of head_.
  alignas(kCacheLineSize) std::atomic<std::size_t> tail_{0};
  alignas(kCacheLineSize) std::size_t head_cache_{0};
  // Read-only after construction (shared reads of a clean line are free).
  alignas(kCacheLineSize) const std::size_t mask_;
  const std::unique_ptr<T[]> slots_;
};

}  // namespace rcs::lockfree
