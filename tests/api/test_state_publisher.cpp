// The publish step of the state stream (StatePublisher), driven by hand: no sockets, no timer,
// no threads, no sleeps. Each on_timer() call is one readable publish timer.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "rcs/api/codec.hpp"
#include "rcs/api/state_publisher.hpp"

namespace rcs::api {
namespace {

// Returns the scripted sequences, one per snapshot() call. Like a seqlock-backed source read
// twice within one control cycle, it may return the same sequence again.
class ScriptedState : public StateSource {
 public:
  explicit ScriptedState(std::vector<std::uint64_t> sequences) : seqs_(std::move(sequences)) {}
  RobotStateSnapshot snapshot() const override {
    RobotStateSnapshot s;
    s.sequence = seqs_.at(std::min(calls_, seqs_.size() - 1));
    s.timestamp_ns = 1000 * s.sequence;
    ++calls_;
    return s;
  }
  std::size_t calls() const { return calls_; }

 private:
  std::vector<std::uint64_t> seqs_;
  mutable std::size_t calls_ = 0;
};

// Stands in for the PUB socket: decodes every message and records the ones it takes.
struct RecordingSocket {
  std::vector<std::uint64_t> sequences;
  bool accept = true;
  bool operator()(ByteView msg) {
    const auto d = decode_state(msg);
    EXPECT_TRUE(d) << d.error.message;
    if (d && accept) sequences.push_back(d.value->sequence);
    return accept;
  }
};

using Seqs = std::vector<std::uint64_t>;

TEST(StatePublisher, SameSequenceTwiceIsPublishedOnceAndFoldedOnce) {
  ScriptedState state({42, 42});
  StatePublisher publisher(state);
  RecordingSocket socket;
  EXPECT_TRUE(publisher.on_timer(1, std::ref(socket)));
  EXPECT_FALSE(publisher.on_timer(1, std::ref(socket)));
  EXPECT_EQ(state.calls(), 2U);
  EXPECT_EQ(socket.sequences, Seqs{42});
  EXPECT_EQ(publisher.published(), 1U);
  EXPECT_EQ(publisher.ticks_folded(), 1U);
}

TEST(StatePublisher, OnlySequencesPastTheLastPublishedOneAreSent) {
  // A source that repeats and even goes back (it must not, but the stream stays increasing).
  ScriptedState state({0, 0, 3, 3, 2, 4, 4, 9});
  StatePublisher publisher(state);
  RecordingSocket socket;
  for (int tick = 0; tick < 8; ++tick) publisher.on_timer(1, std::ref(socket));
  EXPECT_EQ(socket.sequences, (Seqs{0, 3, 4, 9}));  // the first one is sent even if it is 0
  EXPECT_EQ(publisher.published(), 4U);
  EXPECT_EQ(publisher.ticks_folded(), 4U);
}

TEST(StatePublisher, EveryTickIsEitherPublishedOrFolded) {
  ScriptedState state({5, 6, 6, 7});
  StatePublisher publisher(state);
  RecordingSocket socket;
  EXPECT_TRUE(publisher.on_timer(1, std::ref(socket)));   // on time
  EXPECT_TRUE(publisher.on_timer(3, std::ref(socket)));   // late: 2 ticks folded into it
  EXPECT_FALSE(publisher.on_timer(2, std::ref(socket)));  // late and nothing new: both folded
  socket.accept = false;
  EXPECT_FALSE(publisher.on_timer(1, std::ref(socket)));  // the socket refused it: folded
  socket.accept = true;
  EXPECT_TRUE(publisher.on_timer(1, std::ref(socket)));  // 7 was never published: sent now
  EXPECT_EQ(socket.sequences, (Seqs{5, 6, 7}));
  EXPECT_EQ(publisher.published(), 3U);
  EXPECT_EQ(publisher.ticks_folded(), 5U);
  EXPECT_EQ(publisher.published() + publisher.ticks_folded(), 1U + 3U + 2U + 1U + 1U);
}

}  // namespace
}  // namespace rcs::api
