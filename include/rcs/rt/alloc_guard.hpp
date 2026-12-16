// Allocation guard: turns "the RT loop never allocates" from a code-review rule into a crash.
//
// A thread can flag itself as real-time. In builds with RCS_ALLOC_GUARD=ON (dev, clang-dev, asan,
// tsan presets), any heap allocation or free on a flagged thread prints a message to stderr and
// calls std::abort(). That covers malloc, calloc, realloc, reallocarray, free, aligned_alloc,
// posix_memalign, memalign, valloc and pvalloc, and through them operator new/new[]/delete
// (libstdc++ implements those on top of malloc/free/aligned_alloc).
//
// How the allocator is intercepted (src/rt/alloc_guard.cpp):
//   - normal builds: this library defines malloc & co. in the executable. ELF symbol interposition
//     sends every call (including glibc-internal and libstdc++ ones) to these definitions, which
//     check the flag and forward to glibc's __libc_malloc & co.
//   - ASan/TSan builds: the sanitizer runtime already owns malloc, so the guard registers
//     __sanitizer_install_malloc_and_free_hooks callbacks instead, which run on every
//     allocation and free.
// Release builds (RCS_ALLOC_GUARD=OFF) keep the flag functions but never check them.
#pragma once

namespace rcs::rt {

/// True when this binary was built with the allocation guard (RCS_ALLOC_GUARD=ON).
[[nodiscard]] bool alloc_guard_compiled_in() noexcept;

/// Marks (or unmarks) the calling thread as real-time.
void set_thread_rt_flag(bool is_rt) noexcept;

/// Whether the calling thread is currently marked as real-time.
[[nodiscard]] bool thread_rt_flag() noexcept;

/// RAII: marks the calling thread as real-time for the lifetime of the object and restores the
/// previous state afterwards. RtThread holds one around its loop.
class ScopedRtFlag {
 public:
  ScopedRtFlag() noexcept : previous_(thread_rt_flag()) { set_thread_rt_flag(true); }
  ~ScopedRtFlag() { set_thread_rt_flag(previous_); }
  ScopedRtFlag(const ScopedRtFlag&) = delete;
  ScopedRtFlag& operator=(const ScopedRtFlag&) = delete;
  ScopedRtFlag(ScopedRtFlag&&) = delete;
  ScopedRtFlag& operator=(ScopedRtFlag&&) = delete;

 private:
  bool previous_;
};

}  // namespace rcs::rt
