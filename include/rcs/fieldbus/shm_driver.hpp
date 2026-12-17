// ShmDriver: the server's RobotDriver for the rcs_plant process, over the shared-memory process
// image (rcs/fieldbus/process_image.hpp).
//
// Per cycle the RT loop calls read() then write(), as for any RobotDriver:
//
//   read(state)   load the plant's latest FeedbackMsg (seqlock, bounded attempts), check its
//                 checksum, and decide whether it is fresh (its heartbeat advanced):
//                   fresh                          -> kOk, the new sample
//                   stale, <= stale_tolerance      -> kOk, the previous sample again (same seq):
//                     in a row                        a missed cycle, counted and bridged, as an
//                                                     EtherCAT master keeps the last inputs when
//                                                     one frame is lost
//                   stale, > stale_tolerance       -> kNotConnected: the plant's heartbeat has
//                     in a row, or never fresh        stalled; status().connected = false
//                   checksum mismatch              -> kReadFailed (out unchanged)
//                   fresh, but the plant reports   -> kDeviceFault (out unchanged)
//                     a simulation fault, or that
//                     it is braking instead of
//                     following *our* commands
//   write(cmd)    publish a CommandMsg (heartbeat+1, our session, timestamp, the tool bit,
//                 checksum). Always
//                 kOk once constructed: the image is plain memory, so the write cannot fail;
//                 whether the plant uses it shows up in the feedback's echo and status word.
//
// Plant-death detection: with stale_tolerance = 1, the second consecutive stale read returns
// kNotConnected. After a SIGKILL the first server cycle may still find the plant's last sample
// fresh, so the fault is raised at most 3 server cycles after the kill. ControlCycle (M6) faults
// on the first failed read with its default read_error_limit = 1.
//
// Round trip: every command carries its write time, and the plant echoes the heartbeat, session
// and stamp of the command it applied, with its own read and write times. read() turns each new
// echo of our own session into four latency samples (ShmLatency) and a "round trip in cycles"
// count. All latency recording is allocation-free (fixed-bucket histograms).
//
// The scene channel (item poses, the held item) is not part of the control loop: read_scene()
// may be called from any thread, e.g. the API thread building a state message.
//
// Threads: read()/write() from one RT thread. status(), link_stats(), latency(), read_scene()
// from any thread.
// Construction and destruction are not RT-safe (shm_open, mmap, sleeping). Destroy only after the
// RT loop has stopped: the destructor writes one last command with kControlEnable clear, so the
// plant brakes at once instead of after its timeout.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>

#include "rcs/driver/robot_driver.hpp"
#include "rcs/fieldbus/process_image.hpp"
#include "rcs/fieldbus/shared_memory.hpp"
#include "rcs/rt/timing_stats.hpp"

namespace rcs::fieldbus {

struct ShmDriverConfig {
  /// POSIX shared-memory name of the process image (created by rcs_plant).
  std::string shm_name{"/rcs_fieldbus"};
  /// Consecutive cycles without a fresh plant sample that read() bridges with the previous one.
  /// One more and the plant counts as lost. 0 = any missed cycle is a lost plant.
  std::uint32_t stale_tolerance{1};
  /// Seqlock read attempts per read() (>= 1). A write takes ~100 ns once per millisecond, so a
  /// second attempt practically always succeeds.
  std::uint32_t read_attempts{4};
  /// How long the constructor waits for the plant to create and initialise the image.
  std::chrono::milliseconds attach_timeout{5000};
  /// Before taking the command-writer role, watch the command heartbeat this long and refuse to
  /// attach if another server is still writing.
  std::chrono::milliseconds writer_check{20};

  /// Throws std::invalid_argument on a bad value.
  void validate() const;
};

/// Distribution buckets.
inline constexpr std::size_t kStreakBuckets = 8;  ///< stale streaks of 1..7 cycles, then >= 8
inline constexpr std::size_t kDelayBuckets = 6;   ///< round trips of 1..5 cycles, then >= 6

/// Link counters (totals since construction).
struct ShmLinkStats {
  std::uint64_t fresh_samples{0};
  /// Reads that found no new sample (bridged or not).
  std::uint64_t missed_cycles{0};
  /// Missed cycles answered with the previous sample (within stale_tolerance).
  std::uint64_t bridged_cycles{0};
  /// Transitions from "connected" to "plant lost".
  std::uint64_t plant_lost_events{0};
  std::uint64_t checksum_errors{0};
  /// Reads where every seqlock attempt overlapped a write (or the sequence was stuck odd).
  std::uint64_t busy_reads{0};
  /// Seqlock attempts that had to be retried.
  std::uint64_t seqlock_retries{0};
  std::uint64_t device_fault_reads{0};
  std::uint32_t current_stale_streak{0};
  std::uint32_t max_stale_streak{0};
  /// stale_streaks[n-1] = runs of exactly n consecutive missed cycles that ended with a fresh
  /// sample (the last bucket counts runs of kStreakBuckets or more). The run in progress is not
  /// included.
  std::array<std::uint64_t, kStreakBuckets> stale_streaks{};
  /// round_trip_cycles[n-1] = fresh samples whose echoed command was the n-th most recent one we
  /// had written (1 = the plant acted on our latest command: a one-cycle round trip).
  std::array<std::uint64_t, kDelayBuckets> round_trip_cycles{};
  std::uint64_t commands_written{0};
  // Latest fresh sample.
  std::uint64_t plant_heartbeat{0};
  std::uint64_t plant_session{0};
  std::uint32_t plant_status{0};
};

/// One-way and round-trip latencies, recorded once per new echo of one of our commands.
/// Single writer (the RT thread), any reader (snapshot()).
struct ShmLatency {
  rt::LatencyHistogram round_trip;  ///< server write -> server read of the feedback for it
  rt::LatencyHistogram to_plant;    ///< server write -> plant read
  rt::LatencyHistogram plant_step;  ///< plant read -> plant write (includes the physics step)
  rt::LatencyHistogram to_server;   ///< plant write -> server read
};

class ShmDriver final : public driver::RobotDriver {
 public:
  /// Attaches to the image (waits up to attach_timeout for the plant to create it) and claims
  /// the command channel. Throws std::invalid_argument (config), std::runtime_error (no image,
  /// or another server is writing commands) or std::system_error.
  explicit ShmDriver(ShmDriverConfig config = {});
  /// Writes a final command with kControlEnable clear (the plant brakes at once).
  ~ShmDriver() override;

  ShmDriver(const ShmDriver&) = delete;
  ShmDriver& operator=(const ShmDriver&) = delete;
  ShmDriver(ShmDriver&&) = delete;
  ShmDriver& operator=(ShmDriver&&) = delete;

  [[nodiscard]] driver::DriverResult read(driver::JointState& out) noexcept override;
  [[nodiscard]] driver::DriverResult write(const driver::JointCommand& cmd) noexcept override;
  [[nodiscard]] driver::DriverStatus status() const noexcept override;

  [[nodiscard]] ShmLinkStats link_stats() const noexcept;
  /// The plant's latest scene message (item poses, held item). False if none was written yet,
  /// every read attempt overlapped a write, or the checksum failed (out unchanged). Any thread.
  [[nodiscard]] bool read_scene(SceneMsg& out) const noexcept;
  [[nodiscard]] const ShmLatency& latency() const noexcept { return latency_; }
  [[nodiscard]] std::uint64_t session() const noexcept { return session_; }
  [[nodiscard]] const ShmDriverConfig& config() const noexcept { return config_; }
  /// The mapped image (tests, observers).
  [[nodiscard]] ProcessImage& image() const noexcept { return mapping_.image(); }

 private:
  driver::DriverResult finish_read(driver::DriverResult result) noexcept;
  void on_fresh(const FeedbackMsg& fb, std::int64_t now_ns) noexcept;
  void end_streak() noexcept;
  void set_connected(bool connected) noexcept;

  ShmDriverConfig config_;
  ImageMapping mapping_;
  std::uint64_t session_;

  // RT-thread state.
  driver::JointState sample_{};  // latest fresh sample
  std::uint64_t last_heartbeat_{0};
  std::uint64_t last_session_{0};
  std::uint64_t last_echo_{0};  // newest command heartbeat whose round trip was recorded
  std::uint64_t written_{0};    // heartbeat of the last command written
  std::uint32_t stale_streak_{0};
  bool ever_fresh_{false};
  bool connected_rt_{false};

  // Published (single writer: the RT thread; relaxed).
  std::atomic<bool> connected_{false};
  std::atomic<driver::DriverResult> last_read_{driver::DriverResult::kNotConnected};
  std::atomic<driver::DriverResult> last_write_{driver::DriverResult::kNotConnected};
  std::atomic<std::uint64_t> reads_{0};
  std::atomic<std::uint64_t> read_errors_{0};
  std::atomic<std::uint64_t> writes_{0};
  std::atomic<std::uint64_t> fresh_{0};
  std::atomic<std::uint64_t> missed_{0};
  std::atomic<std::uint64_t> bridged_{0};
  std::atomic<std::uint64_t> lost_events_{0};
  std::atomic<std::uint64_t> checksum_errors_{0};
  std::atomic<std::uint64_t> busy_reads_{0};
  std::atomic<std::uint64_t> retries_{0};
  std::atomic<std::uint64_t> device_faults_{0};
  std::atomic<std::uint32_t> streak_pub_{0};
  std::atomic<std::uint32_t> max_streak_{0};
  std::array<std::atomic<std::uint64_t>, kStreakBuckets> streaks_{};
  std::array<std::atomic<std::uint64_t>, kDelayBuckets> round_trip_cycles_{};
  std::atomic<std::uint64_t> plant_heartbeat_{0};
  std::atomic<std::uint64_t> plant_session_{0};
  std::atomic<std::uint32_t> plant_status_{0};
  ShmLatency latency_;
};

}  // namespace rcs::fieldbus
