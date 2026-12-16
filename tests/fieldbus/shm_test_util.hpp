// Helpers for tests that create POSIX shared-memory objects: unique names, and removal at the end
// of the test even when it fails.
#pragma once

#include <unistd.h>

#include <atomic>
#include <string>
#include <utility>

#include "rcs/fieldbus/shared_memory.hpp"

namespace rcs::testing {

/// "/rcs_test_<tag>_<pid>_<n>": unique per process and call, so parallel ctest jobs never share
/// an object.
inline std::string unique_shm_name(const std::string& tag) {
  static std::atomic<int> counter{0};
  return "/rcs_test_" + tag + "_" + std::to_string(::getpid()) + "_" +
         std::to_string(counter.fetch_add(1));
}

/// Unlinks the name on scope exit.
class ShmNameGuard {
 public:
  explicit ShmNameGuard(std::string name) : name_(std::move(name)) {
    fieldbus::SharedMemory::unlink(name_);  // a leftover from a crashed earlier run
  }
  ~ShmNameGuard() { fieldbus::SharedMemory::unlink(name_); }
  ShmNameGuard(const ShmNameGuard&) = delete;
  ShmNameGuard& operator=(const ShmNameGuard&) = delete;
  ShmNameGuard(ShmNameGuard&&) = delete;
  ShmNameGuard& operator=(ShmNameGuard&&) = delete;

  [[nodiscard]] const std::string& name() const noexcept { return name_; }

 private:
  std::string name_;
};

}  // namespace rcs::testing
