// TrajectoryStream: how planned motions reach the RT thread (M5).
//
// The planner thread turns each planned motion into 1 kHz samples (q, qd, qdd) and hands them to
// the RT thread in fixed-size chunks. The chunks live in a pool that is allocated once, in the
// constructor; after that nobody allocates. Two SPSC rings of chunk indices move them around:
//
//   planner thread                                          RT thread
//     acquire()  <------ free ring  (RT -> planner) ------  release_front()
//     publish()  ------> filled ring (planner -> RT) ----->  front()
//
// So a chunk index is in exactly one place at any time: the free ring, the planner's hands, the
// filled ring, or the RT thread's hands. Each ring holds at most every index of the pool, so a
// push can never fail. The rings' release/acquire pairs also publish the chunk's contents: the
// planner fills the chunk, then publish() pushes its index (release); the RT thread's front()
// pops it (acquire) and sees the filled chunk. The same happens in the other direction when the
// RT thread returns a chunk the planner then overwrites.
//
// Chunk boundaries carry meaning, so the RT thread never has to look inside a chunk for events:
// a chunk never spans two motions or a change of the tool output (suction) or of the payload. A
// job ends with a marker chunk without samples (kChunkJobEnd, plus kChunkJobFailed if the
// planner gave up).
//
// Threads: acquire()/publish() from one planner thread; front()/release_front() from the RT
// thread. The observers (queued(), available()) from anywhere.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>

#include "rcs/lockfree/spsc_ring.hpp"
#include "rcs/motion/setpoint.hpp"

namespace rcs::motion {

/// Samples per chunk: 128 ms at 1 kHz.
inline constexpr std::size_t kChunkSamples = 128;

/// One 1 kHz reference point.
struct StreamSample {
  JointVector q{};
  JointVector qd{};
  JointVector qdd{};
};

/// Rigid payload on the tool for the controller's dynamics model (the held item), in the tool
/// frame. mass == 0: none.
struct PayloadSpec {
  double mass{0.0};                     ///< kg
  std::array<double, 3> com{};          ///< centre of mass, m
  std::array<double, 9> inertia_com{};  ///< rotational inertia about the COM, row-major, kg m^2

  friend bool operator==(const PayloadSpec&, const PayloadSpec&) = default;
};

enum ChunkFlag : std::uint32_t {
  kChunkMotionStart = 1U << 0,  ///< first chunk of a motion
  kChunkMotionEnd = 1U << 1,    ///< last chunk of a motion (its last sample is at rest)
  kChunkJobEnd = 1U << 2,       ///< marker: the job has no more motions (count == 0)
  kChunkJobFailed = 1U << 3,    ///< with kChunkJobEnd: the planner could not finish the job
};

struct TrajectoryChunk {
  std::uint64_t job_id{0};
  std::uint32_t motion{0};  ///< motion index within the job: 0, 1, 2, ...
  std::uint32_t flags{0};   ///< ChunkFlag bits
  std::uint32_t count{0};   ///< samples in use, 0..kChunkSamples
  std::uint8_t tool{0};     ///< suction output while this chunk plays
  PayloadSpec payload{};    ///< the controller's payload while this chunk plays
  std::array<StreamSample, kChunkSamples> samples{};
};

class TrajectoryStream {
 public:
  /// Allocates `pool_chunks` chunks (a power of two >= 2). Throws std::invalid_argument
  /// otherwise.
  explicit TrajectoryStream(std::size_t pool_chunks)
      : pool_(std::make_unique<TrajectoryChunk[]>(checked(pool_chunks))),
        size_(pool_chunks),
        filled_(pool_chunks),
        free_(pool_chunks) {
    for (std::size_t i = 0; i < pool_chunks; ++i) {
      static_cast<void>(free_.try_push(static_cast<std::uint32_t>(i)));
    }
  }

  TrajectoryStream(const TrajectoryStream&) = delete;
  TrajectoryStream& operator=(const TrajectoryStream&) = delete;
  TrajectoryStream(TrajectoryStream&&) = delete;
  TrajectoryStream& operator=(TrajectoryStream&&) = delete;
  ~TrajectoryStream() = default;

  // --- planner thread -------------------------------------------------------------------------
  /// A free chunk to fill, reset to empty, or nullptr if every chunk is queued or playing.
  [[nodiscard]] TrajectoryChunk* acquire() noexcept {
    std::uint32_t index = 0;
    if (!free_.try_pop(index)) {
      return nullptr;
    }
    TrajectoryChunk* chunk = &pool_[index];
    chunk->job_id = 0;
    chunk->motion = 0;
    chunk->flags = 0;
    chunk->count = 0;
    chunk->tool = 0;
    chunk->payload = PayloadSpec{};
    return chunk;
  }

  /// Queues a chunk obtained from acquire() for the RT thread.
  void publish(TrajectoryChunk* chunk) noexcept {
    static_cast<void>(filled_.try_push(index_of(chunk)));  // cannot be full: see the file comment
  }

  // --- RT thread ------------------------------------------------------------------------------
  /// The oldest queued chunk, or nullptr. Valid until release_front().
  [[nodiscard]] const TrajectoryChunk* front() noexcept {
    const std::uint32_t* index = filled_.front();
    return index == nullptr ? nullptr : &pool_[*index];
  }

  /// Returns the chunk from front() to the pool. Does nothing if the queue is empty (the
  /// precondition is that front() returned non-null).
  void release_front() noexcept {
    const std::uint32_t* index = filled_.front();
    if (index == nullptr) {
      return;
    }
    const std::uint32_t value = *index;
    filled_.pop_front();
    static_cast<void>(free_.try_push(value));
  }

  // --- any thread -----------------------------------------------------------------------------
  [[nodiscard]] std::size_t capacity() const noexcept { return size_; }
  /// Chunks waiting for the RT thread (approximate while both threads run).
  [[nodiscard]] std::size_t queued() const noexcept { return filled_.size_approx(); }
  /// Chunks free for the planner (approximate).
  [[nodiscard]] std::size_t available() const noexcept { return free_.size_approx(); }

 private:
  static std::size_t checked(std::size_t n) {
    if (n < 2 || (n & (n - 1U)) != 0) {
      throw std::invalid_argument("TrajectoryStream: pool size must be a power of two >= 2");
    }
    return n;
  }
  std::uint32_t index_of(const TrajectoryChunk* chunk) const noexcept {
    return static_cast<std::uint32_t>(chunk - pool_.get());
  }

  std::unique_ptr<TrajectoryChunk[]> pool_;
  std::size_t size_;
  lockfree::SpscRing<std::uint32_t> filled_;
  lockfree::SpscRing<std::uint32_t> free_;
};

}  // namespace rcs::motion
