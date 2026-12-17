// PlantLink: the plant's end of the process image (the "drive" side of the fieldbus).
//
// Each plant cycle:
//   read_command()      load the server's latest CommandMsg (seqlock, bounded attempts), check its
//                       checksum and decide what the drive does this cycle:
//                         fresh command                    -> apply it
//                         stale, <= stale_tolerance in a   -> apply the previous command again
//                           row                               (a missed server cycle)
//                         stale, > stale_tolerance in a    -> server timeout: apply the safe
//                           row, or no command yet            brake
//                         command with kControlEnable clear -> apply the safe brake
//   write_feedback(fb)  stamp the plant session and the checksum into fb and publish it.
//
// Server-death detection mirrors the server's plant-death detection: with stale_tolerance = 1
// the second consecutive cycle without a fresh command brakes, at most 3 plant cycles after the
// server stopped writing. This is what an EtherCAT SyncManager watchdog does in a drive: no new
// process data for a while -> outputs to their safe state.
//
// Threads: read_command() and write_feedback() from the plant's RT thread; stats() from any
// thread. Construction (shm_open, mmap) and destruction are not RT-safe.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>

#include "rcs/fieldbus/process_image.hpp"
#include "rcs/fieldbus/shared_memory.hpp"

namespace rcs::fieldbus {

struct PlantLinkConfig {
  std::string shm_name{"/rcs_fieldbus"};
  /// Consecutive plant cycles without a fresh command in which the previous command is applied
  /// again. One more and the plant brakes. 0 = brake on the first missed command.
  std::uint32_t stale_tolerance{1};
  /// Seqlock read attempts per cycle (>= 1).
  std::uint32_t read_attempts{4};
  /// Refuse to start if another plant is writing feedback to the image (checked this long).
  std::chrono::milliseconds writer_check{20};
  /// Remove the shared-memory name when this PlantLink is destroyed.
  bool unlink_on_exit{false};

  /// Throws std::invalid_argument on a bad value.
  void validate() const;
};

/// The plant's decision for one cycle.
struct CommandInput {
  CommandMsg cmd{};   ///< the command to apply (the latest fresh one); meaningful when `apply`
  bool apply{false};  ///< false: apply the safe brake
  bool fresh{false};  ///< a new command arrived this cycle
  std::uint32_t stale_cycles{0};  ///< consecutive cycles without a fresh command
  std::uint32_t reason{0};        ///< when !apply: kStatusServerTimeout or kStatusDisabled
  std::int64_t read_ns{0};        ///< when the command channel was read
};

struct PlantLinkStats {
  std::uint64_t reads{0};
  std::uint64_t fresh_commands{0};
  std::uint64_t stale_cycles{0};     ///< cycles without a fresh command (bridged or not)
  std::uint64_t server_timeouts{0};  ///< transitions from "linked" to "server timeout"
  std::uint64_t checksum_errors{0};
  std::uint64_t busy_reads{0};
  std::uint64_t seqlock_retries{0};
  std::uint64_t server_sessions{0};  ///< distinct server sessions seen
  std::uint32_t max_stale_streak{0};
  bool server_link{false};
  std::uint64_t server_session{0};
  std::uint64_t feedback_written{0};
};

class PlantLink {
 public:
  /// Creates or reuses the image and claims the feedback channel. Throws std::runtime_error if
  /// another plant is writing feedback, std::invalid_argument on a bad config,
  /// std::system_error on a failed syscall.
  explicit PlantLink(PlantLinkConfig config);
  ~PlantLink();

  PlantLink(const PlantLink&) = delete;
  PlantLink& operator=(const PlantLink&) = delete;
  PlantLink(PlantLink&&) = delete;
  PlantLink& operator=(PlantLink&&) = delete;

  /// RT-safe: bounded, no allocation, no syscall apart from the vDSO clock.
  [[nodiscard]] CommandInput read_command() noexcept;

  /// Sets fb.session and fb.checksum, then publishes fb. The caller fills everything else,
  /// including fb.heartbeat (+1 per cycle). RT-safe.
  void write_feedback(FeedbackMsg& fb) noexcept;
  /// Sets scene.session and scene.checksum, then publishes it on the scene channel. RT-safe.
  void write_scene(SceneMsg& scene) noexcept;

  [[nodiscard]] std::uint64_t session() const noexcept { return session_; }
  [[nodiscard]] PlantLinkStats stats() const noexcept;
  [[nodiscard]] ProcessImage& image() const noexcept { return mapping_.image(); }
  [[nodiscard]] const PlantLinkConfig& config() const noexcept { return config_; }
  [[nodiscard]] bool image_initialised_here() const noexcept { return mapping_.initialised_here(); }

 private:
  PlantLinkConfig config_;
  ImageMapping mapping_;
  std::uint64_t session_;

  // RT-thread state.
  CommandMsg current_{};
  std::uint64_t last_heartbeat_{0};
  std::uint64_t last_session_{0};
  std::uint32_t stale_{0};
  bool ever_fresh_{false};
  bool linked_{false};

  // Published (single writer, relaxed).
  std::atomic<std::uint64_t> reads_{0};
  std::atomic<std::uint64_t> fresh_{0};
  std::atomic<std::uint64_t> stale_cycles_{0};
  std::atomic<std::uint64_t> timeouts_{0};
  std::atomic<std::uint64_t> checksum_errors_{0};
  std::atomic<std::uint64_t> busy_reads_{0};
  std::atomic<std::uint64_t> retries_{0};
  std::atomic<std::uint64_t> sessions_{0};
  std::atomic<std::uint32_t> max_stale_{0};
  std::atomic<bool> linked_pub_{false};
  std::atomic<std::uint64_t> server_session_{0};
  std::atomic<std::uint64_t> written_{0};
};

}  // namespace rcs::fieldbus
