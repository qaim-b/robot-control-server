// Internal: detects builds whose runtime replaces the allocator and memory-locking calls.
#pragma once

// ASan/TSan/MSan own malloc, and their mlockall interceptors return 0 without locking anything.
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define RCS_SANITIZER_ALLOCATOR 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer) || \
    __has_feature(memory_sanitizer)
#define RCS_SANITIZER_ALLOCATOR 1
#endif
#endif
#ifndef RCS_SANITIZER_ALLOCATOR
#define RCS_SANITIZER_ALLOCATOR 0
#endif
