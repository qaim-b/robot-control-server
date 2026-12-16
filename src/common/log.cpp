#include "rcs/common/log.hpp"

#include <atomic>
#include <cstdio>

namespace rcs::log {
namespace {

std::atomic<Level> g_level{Level::kInfo};

const char* level_name(Level level) noexcept {
  switch (level) {
    case Level::kDebug:
      return "debug";
    case Level::kInfo:
      return "info";
    case Level::kWarn:
      return "warn";
    case Level::kError:
      return "error";
    case Level::kOff:
      break;
  }
  return "?";
}

}  // namespace

void set_level(Level new_level) noexcept {
  g_level.store(new_level, std::memory_order_relaxed);
}

Level level() noexcept {
  return g_level.load(std::memory_order_relaxed);
}

void vlog(Level lvl, const char* fmt, std::va_list args) noexcept {
  if (lvl < level() || lvl == Level::kOff) {
    return;
  }
  char message[1024];
  std::vsnprintf(message, sizeof message, fmt, args);
  std::fprintf(stderr, "[rcs %s] %s\n", level_name(lvl), message);
}

#define RCS_LOG_FORWARD(lvl) \
  std::va_list args;         \
  va_start(args, fmt);       \
  vlog((lvl), fmt, args);    \
  va_end(args)

void debug(const char* fmt, ...) noexcept {
  RCS_LOG_FORWARD(Level::kDebug);
}
void info(const char* fmt, ...) noexcept {
  RCS_LOG_FORWARD(Level::kInfo);
}
void warn(const char* fmt, ...) noexcept {
  RCS_LOG_FORWARD(Level::kWarn);
}
void error(const char* fmt, ...) noexcept {
  RCS_LOG_FORWARD(Level::kError);
}

#undef RCS_LOG_FORWARD

}  // namespace rcs::log
