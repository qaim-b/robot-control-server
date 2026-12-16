// One tick of the state stream (docs/protocol.md section 6), kept apart from the PUB socket and
// the timerfd so it can be tested on its own, without threads or timing.
//
// The protocol promises that `sequence` strictly increases from one state message to the next.
// A StateSource does not promise that by itself: a seqlock read of the RT thread's snapshot
// returns the same control cycle when it is read twice within one 1 ms cycle, which happens
// whenever two publish ticks land in the same cycle (a late tick followed by an on-time one, or a
// publish rate above the control rate). So the publisher remembers the last sequence it handed to
// the socket and does not publish a snapshot that has not advanced past it. That tick is counted
// with the folded ticks: it produced no message, and the next tick publishes the then-latest
// state, exactly as after a late wake-up.
//
// Used by the API thread only. published() and ticks_folded() may be read from any thread.
#pragma once

#include <atomic>
#include <cstdint>

#include "rcs/api/backend.hpp"
#include "rcs/api/codec.hpp"

namespace rcs::api {

class StatePublisher {
 public:
  explicit StatePublisher(StateSource& state) noexcept : state_(state) {}

  StatePublisher(const StatePublisher&) = delete;
  StatePublisher& operator=(const StatePublisher&) = delete;

  // Handles one readable publish timer: `expirations` ticks (>= 1) have passed since the last
  // call. Reads one snapshot. If its sequence is past the last published one (or nothing has been
  // published yet), encodes it and calls `send(ByteView) -> bool`, which returns true if the
  // socket took the message. Returns true if a message was published.
  //
  // Accounting: every tick ends either in a published message or in ticks_folded(), so over any
  // interval published + folded = timer ticks.
  template <typename Send>
  bool on_timer(std::uint64_t expirations, Send&& send) {
    const std::uint64_t ticks = expirations > 0 ? expirations : 1;
    const RobotStateSnapshot s = state_.snapshot();
    if (have_last_ && s.sequence <= last_sequence_) {
      folded_.fetch_add(ticks, std::memory_order_relaxed);  // no new sample since the last one
      return false;
    }
    encode_state(s, buf_);
    if (!send(ByteView(buf_.data(), buf_.size()))) {
      folded_.fetch_add(ticks, std::memory_order_relaxed);
      return false;
    }
    // Late ticks (expirations > 1) are folded into this one message.
    folded_.fetch_add(ticks - 1, std::memory_order_relaxed);
    published_.fetch_add(1, std::memory_order_relaxed);
    have_last_ = true;
    last_sequence_ = s.sequence;
    return true;
  }

  // State messages handed to the socket.
  std::uint64_t published() const noexcept { return published_.load(std::memory_order_relaxed); }
  // Timer ticks that produced no message: late ticks folded into one publish, and ticks whose
  // snapshot had not advanced past the last published sequence.
  std::uint64_t ticks_folded() const noexcept { return folded_.load(std::memory_order_relaxed); }

 private:
  StateSource& state_;
  Bytes buf_;  // reused: no allocation per tick once it has grown to one message
  bool have_last_ = false;
  std::uint64_t last_sequence_ = 0;
  std::atomic<std::uint64_t> published_{0};
  std::atomic<std::uint64_t> folded_{0};
};

}  // namespace rcs::api
