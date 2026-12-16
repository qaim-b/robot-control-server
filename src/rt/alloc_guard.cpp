// Allocation guard implementation. See include/rcs/rt/alloc_guard.hpp for the contract.
//
// The flag functions and the allocator interposition live in the same translation unit on
// purpose: rcs_rt is a static library, and any binary that flags a thread as RT references
// set_thread_rt_flag(). That pulls this object file, and with it the malloc definitions, into
// the executable.
#include "rcs/rt/alloc_guard.hpp"

#include <malloc.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdlib>

// Sanitizer runtimes (ASan, TSan, MSan) replace malloc themselves; we must not define it too.
#include "sanitizers.hpp"

#ifndef RCS_ALLOC_GUARD_ENABLED
#define RCS_ALLOC_GUARD_ENABLED 0
#endif

namespace rcs::rt {
namespace {

// constinit + trivial type: no dynamic TLS initialiser, and initial-exec model, so reading the
// flag from inside malloc is a single %fs-relative load that can never itself allocate.
constinit thread_local bool t_is_rt __attribute__((tls_model("initial-exec"))) = false;

}  // namespace

bool alloc_guard_compiled_in() noexcept {
  return RCS_ALLOC_GUARD_ENABLED != 0;
}

void set_thread_rt_flag(bool is_rt) noexcept {
  t_is_rt = is_rt;
}

bool thread_rt_flag() noexcept {
  return t_is_rt;
}

}  // namespace rcs::rt

#if RCS_ALLOC_GUARD_ENABLED

#if RCS_SANITIZER_ALLOCATOR
extern "C" {
// From <sanitizer/allocator_interface.h> and <sanitizer/common_interface_defs.h>, declared here
// because gcc does not ship every sanitizer header.
int __sanitizer_install_malloc_and_free_hooks(void (*malloc_hook)(const volatile void*,
                                                                  std::size_t),
                                              void (*free_hook)(const volatile void*));
void __sanitizer_print_stack_trace();
}
#endif

namespace {

std::size_t append(char* buf, std::size_t pos, std::size_t cap, const char* text) noexcept {
  while (*text != '\0' && pos + 1 < cap) {
    buf[pos++] = *text++;
  }
  return pos;
}

std::size_t append_number(char* buf, std::size_t pos, std::size_t cap, std::size_t value) noexcept {
  char digits[24];
  std::size_t n = 0;
  do {
    digits[n++] = static_cast<char>('0' + value % 10U);
    value /= 10U;
  } while (value != 0 && n < sizeof digits);
  while (n > 0 && pos + 1 < cap) {
    buf[pos++] = digits[--n];
  }
  return pos;
}

// Reports the violation with write(2) only (no allocation, no stdio) and aborts.
[[noreturn]] void violation(const char* what, std::size_t bytes) noexcept {
  rcs::rt::set_thread_rt_flag(false);  // anything below may allocate without recursing here
  char msg[192];
  std::size_t len = 0;
  len = append(msg, len, sizeof msg, "rcs alloc guard: ");
  len = append(msg, len, sizeof msg, what);
  len = append(msg, len, sizeof msg, "(");
  len = append_number(msg, len, sizeof msg, bytes);
  len = append(msg, len, sizeof msg, " bytes) on a real-time thread - aborting\n");
  [[maybe_unused]] const ssize_t written = ::write(STDERR_FILENO, msg, len);
#if RCS_SANITIZER_ALLOCATOR
  __sanitizer_print_stack_trace();
#endif
  std::abort();
}

inline void check(const char* what, std::size_t bytes) noexcept {
  if (__builtin_expect(rcs::rt::thread_rt_flag(), 0)) {
    violation(what, bytes);
  }
}

}  // namespace

#if RCS_SANITIZER_ALLOCATOR

namespace {

void on_malloc(const volatile void* /*ptr*/, std::size_t bytes) noexcept {
  check("malloc", bytes);
}

void on_free(const volatile void* ptr) noexcept {
  if (ptr != nullptr) {
    check("free", 0);
  }
}

// Installed during static initialisation, before main() and before any RT thread exists.
[[maybe_unused]] const int g_hooks_installed =
    __sanitizer_install_malloc_and_free_hooks(&on_malloc, &on_free);

}  // namespace

#else  // !RCS_SANITIZER_ALLOCATOR: interpose the C allocator.

extern "C" {

// glibc's real allocator entry points (exported, GLIBC_2.2.5).
void* __libc_malloc(std::size_t size) noexcept;
void* __libc_calloc(std::size_t count, std::size_t size) noexcept;
void* __libc_realloc(void* ptr, std::size_t size) noexcept;
void __libc_free(void* ptr) noexcept;
void* __libc_memalign(std::size_t alignment, std::size_t size) noexcept;
void* __libc_valloc(std::size_t size) noexcept;
void* __libc_pvalloc(std::size_t size) noexcept;

void* malloc(std::size_t size) noexcept {
  check("malloc", size);
  return __libc_malloc(size);
}

void* calloc(std::size_t count, std::size_t size) noexcept {
  check("calloc", count * size);
  return __libc_calloc(count, size);
}

void* realloc(void* ptr, std::size_t size) noexcept {
  check("realloc", size);
  return __libc_realloc(ptr, size);
}

void* reallocarray(void* ptr, std::size_t count, std::size_t size) noexcept {
  std::size_t bytes = 0;
  if (__builtin_mul_overflow(count, size, &bytes)) {
    errno = ENOMEM;
    return nullptr;
  }
  check("reallocarray", bytes);
  return __libc_realloc(ptr, bytes);
}

void free(void* ptr) noexcept {
  if (ptr != nullptr) {  // free(nullptr) is a no-op, harmless on an RT thread
    check("free", 0);
  }
  __libc_free(ptr);
}

void* aligned_alloc(std::size_t alignment, std::size_t size) noexcept {
  check("aligned_alloc", size);
  return __libc_memalign(alignment, size);
}

void* memalign(std::size_t alignment, std::size_t size) noexcept {
  check("memalign", size);
  return __libc_memalign(alignment, size);
}

int posix_memalign(void** out, std::size_t alignment, std::size_t size) noexcept {
  check("posix_memalign", size);
  if (alignment == 0 || alignment % sizeof(void*) != 0 || (alignment & (alignment - 1)) != 0) {
    return EINVAL;
  }
  void* ptr = __libc_memalign(alignment, size);
  if (ptr == nullptr) {
    return ENOMEM;
  }
  *out = ptr;
  return 0;
}

void* valloc(std::size_t size) noexcept {
  check("valloc", size);
  return __libc_valloc(size);
}

void* pvalloc(std::size_t size) noexcept {
  check("pvalloc", size);
  return __libc_pvalloc(size);
}

}  // extern "C"

#endif  // RCS_SANITIZER_ALLOCATOR
#endif  // RCS_ALLOC_GUARD_ENABLED
