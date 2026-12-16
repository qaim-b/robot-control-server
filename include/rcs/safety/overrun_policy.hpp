// RT overrun policy: tolerate isolated overruns, fault on a storm of consecutive ones.
//
// One late cycle costs one stale command and is recorded (rcs_loop_overruns_total). N late cycles
// in a row mean the loop can no longer keep its period (CPU starvation, a stuck driver, a
// runaway computation), and the controller must stop trusting its own timing: Fault.
//
// Fed once per cycle with CycleInfo::previous_overran. update() returns true exactly once per
// storm, on the cycle the count reaches the limit (edge-triggered), so a storm is counted as one
// fault. RT-only, noexcept, no allocation.
#pragma once

#include <cstdint>

namespace rcs::safety {

class OverrunPolicy {
 public:
  /// `limit` = consecutive overruns that trigger the fault; 0 disables the policy.
  explicit constexpr OverrunPolicy(std::uint32_t limit) noexcept : limit_(limit) {}

  /// Records whether the previous cycle overran. Returns true on the cycle the limit is reached.
  constexpr bool update(bool previous_overran) noexcept {
    if (!previous_overran) {
      consecutive_ = 0;
      return false;
    }
    ++consecutive_;
    if (consecutive_ > longest_) {
      longest_ = consecutive_;
    }
    return limit_ != 0 && consecutive_ == limit_;
  }

  /// Forgets the current run (used on recovery).
  constexpr void reset() noexcept { consecutive_ = 0; }

  [[nodiscard]] constexpr std::uint32_t consecutive() const noexcept { return consecutive_; }
  [[nodiscard]] constexpr std::uint32_t longest() const noexcept { return longest_; }
  [[nodiscard]] constexpr std::uint32_t limit() const noexcept { return limit_; }

 private:
  std::uint32_t limit_;
  std::uint32_t consecutive_{0};
  std::uint32_t longest_{0};
};

}  // namespace rcs::safety
