#include "rcs/obs/binary_logger.hpp"

#include <cerrno>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <system_error>
#include <vector>

#include "rcs/obs/metrics.hpp"
#include "rcs/rt/clock.hpp"

namespace rcs::obs {

std::string log_fields_schema() {
  std::string out = "fields=";
  for (std::size_t i = 0; i < kLogFields.size(); ++i) {
    const LogField& f = kLogFields[i];
    if (i != 0) {
      out += ',';
    }
    out += f.name;
    out += ':';
    out += f.type;
    out += ':';
    out += std::to_string(f.count);
    out += ':';
    out += std::to_string(f.offset);
  }
  out += '\n';
  return out;
}

BinaryLogger::BinaryLogger(BinaryLoggerConfig config)
    : config_(config), ring_(config.ring_capacity) {
  if (config_.batch_records == 0) {
    throw std::invalid_argument("BinaryLogger: batch_records must be > 0");
  }
}

BinaryLogger::~BinaryLogger() {
  stop();
}

void BinaryLogger::start(const std::string& path, const std::string& metadata) {
  if (thread_.joinable() || file_ != nullptr) {
    throw std::logic_error("BinaryLogger::start called twice");
  }
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) {
    throw std::system_error(errno, std::generic_category(), "BinaryLogger: cannot create " + path);
  }

  std::string schema = log_fields_schema();
  schema += metadata;
  if (!schema.empty() && schema.back() != '\n') {
    schema += '\n';
  }
  LogFileHeader header;
  const std::size_t unpadded = sizeof(LogFileHeader) + schema.size();
  const std::size_t header_size = (unpadded + 63U) / 64U * 64U;  // records start 64-byte aligned
  header.header_size = static_cast<std::uint32_t>(header_size);
  header.schema_size = static_cast<std::uint32_t>(schema.size());
  header.period_ns = config_.period_ns;
  header.start_monotonic_ns = rt::now_ns();
  timespec real{};
  clock_gettime(CLOCK_REALTIME, &real);
  header.start_realtime_ns = rt::to_ns(real);

  const std::vector<char> padding(header_size - unpadded, '\0');
  const bool ok = std::fwrite(&header, sizeof header, 1, f) == 1 &&
                  std::fwrite(schema.data(), 1, schema.size(), f) == schema.size() &&
                  std::fwrite(padding.data(), 1, padding.size(), f) == padding.size() &&
                  std::fflush(f) == 0;
  if (!ok) {
    const int err = errno;
    std::fclose(f);
    throw std::system_error(err, std::generic_category(), "BinaryLogger: cannot write " + path);
  }

  path_ = path;
  file_ = f;
  batch_ = std::make_unique<LogRecord[]>(config_.batch_records);
  stop_requested_.store(false, std::memory_order_relaxed);
  thread_ = std::thread([this] { run(); });
}

void BinaryLogger::stop() {
  if (!thread_.joinable()) {
    return;
  }
  stop_requested_.store(true, std::memory_order_release);
  thread_.join();
}

void BinaryLogger::write_batch(std::size_t n) noexcept {
  Histogram* timer = write_time_.load(std::memory_order_acquire);
  const std::int64_t t0 = timer != nullptr ? rt::now_ns() : 0;
  const std::size_t done = std::fwrite(batch_.get(), sizeof(LogRecord), n, file_);
  if (timer != nullptr) {
    timer->observe_ns(rt::now_ns() - t0);
  }
  if (done != n) {
    write_errors_.store(write_errors_.load(std::memory_order_relaxed) + 1U,
                        std::memory_order_relaxed);
  }
  written_.store(written_.load(std::memory_order_relaxed) + done, std::memory_order_relaxed);
  bytes_.store(bytes_.load(std::memory_order_relaxed) + done * sizeof(LogRecord),
               std::memory_order_relaxed);
}

void BinaryLogger::run() noexcept {
  const std::int64_t flush_every =
      std::chrono::duration_cast<std::chrono::nanoseconds>(config_.flush_interval).count();
  std::int64_t last_flush = rt::now_ns();
  bool dirty = false;
  for (;;) {
    // Read the stop flag *before* draining: everything pushed before stop() was called is then
    // drained by the loop below before we exit.
    const bool stopping = stop_requested_.load(std::memory_order_acquire);
    std::size_t total = 0;
    for (;;) {
      std::size_t n = 0;
      while (n < config_.batch_records && ring_.try_pop(batch_[n])) {
        ++n;
      }
      if (n == 0) {
        break;
      }
      write_batch(n);
      total += n;
      dirty = true;
    }
    const std::int64_t now = rt::now_ns();
    if (dirty && (stopping || now - last_flush >= flush_every)) {
      std::fflush(file_);
      last_flush = now;
      dirty = false;
    }
    if (stopping) {
      break;
    }
    if (total == 0) {
      std::this_thread::sleep_for(config_.poll_interval);
    }
  }
  std::fflush(file_);
  std::fclose(file_);
  file_ = nullptr;
}

void BinaryLogger::register_metrics(MetricsRegistry& registry) {
  registry.counter_fn("rcs_log_records_pushed_total",
                      "Log records the RT thread queued for the logger thread.", {},
                      [this] { return static_cast<double>(pushed()); });
  registry.counter_fn("rcs_log_records_dropped_total",
                      "Log records dropped because the log ring was full (the RT thread never "
                      "waits).",
                      {}, [this] { return static_cast<double>(dropped()); });
  registry.counter_fn("rcs_log_records_written_total",
                      "Log records the logger thread wrote to the file.", {},
                      [this] { return static_cast<double>(written()); });
  registry.counter_fn("rcs_log_bytes_written_total", "Record bytes written to the log file.", {},
                      [this] { return static_cast<double>(bytes_written()); });
  registry.counter_fn("rcs_log_write_errors_total", "Failed or short log file writes.", {},
                      [this] { return static_cast<double>(write_errors()); });
  registry.gauge_fn("rcs_queue_depth", kQueueDepthHelp, {{"queue", "log"}},
                    [this] { return static_cast<double>(depth()); });
  registry.gauge_fn("rcs_queue_capacity", kQueueCapacityHelp, {{"queue", "log"}},
                    [this] { return static_cast<double>(capacity()); });
  Histogram& h = registry.histogram("rcs_log_batch_write_seconds",
                                    "Time the logger thread spent in one fwrite of a batch.");
  write_time_.store(&h, std::memory_order_release);
}

}  // namespace rcs::obs
