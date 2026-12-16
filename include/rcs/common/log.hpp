// Minimal text logging to stderr.
//
// NOT real-time safe: these functions format strings and do I/O. Never call them from a
// real-time thread; the RT thread reports problems through counters and setup reports that a
// non-RT thread logs (see rcs/rt/rt_thread.hpp). M7 replaces this with a binary logger fed
// from an SPSC ring.
#pragma once

#include <cstdarg>

namespace rcs::log {

enum class Level : int { kDebug = 0, kInfo = 1, kWarn = 2, kError = 3, kOff = 4 };

/// Sets the minimum level that is written. Thread-safe.
void set_level(Level level) noexcept;
[[nodiscard]] Level level() noexcept;

/// Writes one line "[rcs <level>] <message>" to stderr with a single fprintf call.
[[gnu::format(printf, 2, 0)]] void vlog(Level level, const char* fmt, std::va_list args) noexcept;

[[gnu::format(printf, 1, 2)]] void debug(const char* fmt, ...) noexcept;
[[gnu::format(printf, 1, 2)]] void info(const char* fmt, ...) noexcept;
[[gnu::format(printf, 1, 2)]] void warn(const char* fmt, ...) noexcept;
[[gnu::format(printf, 1, 2)]] void error(const char* fmt, ...) noexcept;

}  // namespace rcs::log
