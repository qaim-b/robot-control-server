// Cache-line padding and spin-wait helpers shared by the lock-free primitives.
#pragma once

#include <cstddef>

namespace rcs::lockfree {

/// Alignment used to keep data written by different threads apart (no false sharing).
///
/// 128 rather than 64: x86 cache lines are 64 bytes, but Intel's L2 spatial prefetcher fetches
/// lines in 128-byte-aligned pairs, so two hot variables 64 bytes apart can still bounce between
/// cores. folly and crossbeam pad to 128 on x86-64 for the same reason. (We do not use
/// std::hardware_destructive_interference_size: gcc warns that its value is not ABI-stable.)
inline constexpr std::size_t kCacheLineSize = 128;

/// Tells the CPU we are in a spin-wait loop: on x86 `pause` saves power and avoids a
/// memory-order mis-speculation penalty when the awaited value changes.
inline void cpu_relax() noexcept {
#if defined(__x86_64__) || defined(__i386__)
  __builtin_ia32_pause();
#elif defined(__aarch64__)
  __asm__ __volatile__("yield");
#endif
}

}  // namespace rcs::lockfree
