// BinaryLogger: the RT thread hands fixed-size LogRecords to a logger thread, which writes them
// to a file.
//
//   RT thread                          logger thread (non-RT)
//   try_log(rec) --SpscRing<LogRecord>--> drain a batch -> fwrite -> periodic fflush
//
// try_log() is a single SpscRing::try_push: wait-free, no allocation, no lock, no syscall. If the
// ring is full the record is dropped and counted (dropped()); the RT thread never waits for the
// disk. Gaps are visible in the file as missing cycle numbers.
//
// The logger thread polls: when the ring is empty it sleeps poll_interval. (Waking it from the RT
// thread would need a futex syscall per cycle.) At 1 kHz with a 2 ms poll it drains ~2 records
// per wake-up; the ring absorbs disk stalls of up to capacity / rate (8192 records = 8.2 s).
//
// File format: rcs/obs/log_record.hpp. Read it back with scripts/replay_log.py.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

#include "rcs/lockfree/spsc_ring.hpp"
#include "rcs/obs/log_record.hpp"

namespace rcs::obs {

class MetricsRegistry;
class Histogram;

struct BinaryLoggerConfig {
  /// Ring capacity in records (power of two). 8192 * 336 B = 2.75 MiB.
  std::size_t ring_capacity{8192};
  /// Logger thread sleep when the ring is empty.
  std::chrono::microseconds poll_interval{std::chrono::milliseconds(2)};
  /// Records per fwrite.
  std::size_t batch_records{512};
  /// fflush at least this often, so a live file can be replayed.
  std::chrono::milliseconds flush_interval{std::chrono::milliseconds(200)};
  /// RT period, stored in the file header.
  std::int64_t period_ns{1'000'000};
};

class BinaryLogger {
 public:
  explicit BinaryLogger(BinaryLoggerConfig config = {});
  /// stop()s if running.
  ~BinaryLogger();

  BinaryLogger(const BinaryLogger&) = delete;
  BinaryLogger& operator=(const BinaryLogger&) = delete;
  BinaryLogger(BinaryLogger&&) = delete;
  BinaryLogger& operator=(BinaryLogger&&) = delete;

  /// Creates `path` and writes the header. `metadata` lines ("key=value\n") are appended to the
  /// schema text (enum names etc.). Then starts the logger thread. Throws std::system_error if
  /// the file cannot be written, std::logic_error if already started.
  void start(const std::string& path, const std::string& metadata = {});

  /// Writes everything already pushed, closes the file and joins the thread. Idempotent.
  void stop();

  // --- RT side (exactly one producer thread) --------------------------------------------------
  /// Queues one record. Returns false and counts a drop if the ring is full. RT-safe.
  bool try_log(const LogRecord& record) noexcept {
    if (ring_.try_push(record)) {
      bump(pushed_);
      return true;
    }
    bump(dropped_);
    return false;
  }

  // --- observers (any thread) -----------------------------------------------------------------
  [[nodiscard]] std::uint64_t pushed() const noexcept { return load(pushed_); }
  [[nodiscard]] std::uint64_t dropped() const noexcept { return load(dropped_); }
  [[nodiscard]] std::uint64_t written() const noexcept { return load(written_); }
  [[nodiscard]] std::uint64_t bytes_written() const noexcept { return load(bytes_); }
  [[nodiscard]] std::uint64_t write_errors() const noexcept { return load(write_errors_); }
  [[nodiscard]] std::size_t depth() const noexcept { return ring_.size_approx(); }
  [[nodiscard]] std::size_t capacity() const noexcept { return ring_.capacity(); }
  [[nodiscard]] bool running() const noexcept { return thread_.joinable(); }
  [[nodiscard]] const std::string& path() const noexcept { return path_; }

  /// Registers rcs_log_* metrics (records pushed/written/dropped, bytes, ring depth, batch write
  /// time). The logger must outlive the registry's last render().
  void register_metrics(MetricsRegistry& registry);

 private:
  static void bump(std::atomic<std::uint64_t>& c) noexcept {
    c.store(c.load(std::memory_order_relaxed) + 1U, std::memory_order_relaxed);  // one writer
  }
  static std::uint64_t load(const std::atomic<std::uint64_t>& c) noexcept {
    return c.load(std::memory_order_relaxed);
  }
  void run() noexcept;
  void write_batch(std::size_t n) noexcept;

  BinaryLoggerConfig config_;
  lockfree::SpscRing<LogRecord> ring_;
  std::string path_;
  std::FILE* file_{nullptr};
  std::thread thread_;
  std::atomic<bool> stop_requested_{false};
  std::unique_ptr<LogRecord[]> batch_;           // logger-thread buffer, allocated in start()
  std::atomic<Histogram*> write_time_{nullptr};  // optional, set by register_metrics()

  // RT-written
  std::atomic<std::uint64_t> pushed_{0};
  std::atomic<std::uint64_t> dropped_{0};
  // logger-thread-written
  std::atomic<std::uint64_t> written_{0};
  std::atomic<std::uint64_t> bytes_{0};
  std::atomic<std::uint64_t> write_errors_{0};
};

}  // namespace rcs::obs
