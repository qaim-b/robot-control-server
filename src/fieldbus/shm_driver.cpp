#include "rcs/fieldbus/shm_driver.hpp"

#include <unistd.h>

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "rcs/rt/clock.hpp"

namespace rcs::fieldbus {
namespace {

using driver::DriverResult;

// Single-writer counter update: relaxed load + store, no locked read-modify-write.
template <typename T>
void add(std::atomic<T>& counter, T delta) noexcept {
  counter.store(counter.load(std::memory_order_relaxed) + delta, std::memory_order_relaxed);
}
void bump(std::atomic<std::uint64_t>& counter) noexcept {
  add(counter, std::uint64_t{1});
}

}  // namespace

void ShmDriverConfig::validate() const {
  validate_shm_name(shm_name);
  if (read_attempts == 0) {
    throw std::invalid_argument("ShmDriver: read_attempts must be >= 1");
  }
  if (attach_timeout.count() < 0 || writer_check.count() < 0) {
    throw std::invalid_argument("ShmDriver: timeouts must be >= 0");
  }
}

ShmDriver::ShmDriver(ShmDriverConfig config)
    : config_((config.validate(), std::move(config))),
      mapping_(ImageMapping::attach(config_.shm_name, config_.attach_timeout)),
      session_(new_session_id()) {
  ProcessImage& img = mapping_.image();
  if (command_writer_alive(img, config_.writer_check)) {
    throw std::runtime_error("ShmDriver: another server is writing commands to " +
                             config_.shm_name);
  }
  img.header.server_pid.store(::getpid(), std::memory_order_relaxed);
  img.header.server_attaches.fetch_add(1, std::memory_order_relaxed);
  // Baseline: whatever feedback is in the image now may be left over from a dead plant. Only a
  // heartbeat that moves on from here counts as a fresh sample.
  FeedbackMsg fb{};
  if (img.feedback.load_bounded(fb, 64)) {
    last_heartbeat_ = fb.heartbeat;
    last_session_ = fb.session;
  }
}

ShmDriver::~ShmDriver() {
  // A clean disconnect: one last command with the enable bit clear, so the plant brakes in its
  // next cycle instead of waiting for its stale-command timeout.
  CommandMsg msg{};
  msg.heartbeat = written_ + 1U;
  msg.session = session_;
  msg.stamp_ns = rt::now_ns();
  msg.control = 0;
  msg.mode = static_cast<std::uint8_t>(driver::CommandMode::kVelocity);
  seal(msg);
  mapping_.image().command.store(msg);
}

void ShmDriver::set_connected(bool connected) noexcept {
  if (connected == connected_rt_) {
    return;
  }
  if (!connected && ever_fresh_) {
    bump(lost_events_);
  }
  connected_rt_ = connected;
  connected_.store(connected, std::memory_order_relaxed);
}

void ShmDriver::end_streak() noexcept {
  if (stale_streak_ == 0) {
    return;
  }
  const std::size_t bucket = std::min<std::size_t>(stale_streak_, kStreakBuckets) - 1U;
  bump(streaks_[bucket]);
  stale_streak_ = 0;
  streak_pub_.store(0, std::memory_order_relaxed);
}

DriverResult ShmDriver::finish_read(DriverResult result) noexcept {
  if (result != DriverResult::kOk) {
    bump(read_errors_);
  }
  last_read_.store(result, std::memory_order_relaxed);
  return result;
}

void ShmDriver::on_fresh(const FeedbackMsg& fb, std::int64_t now_ns) noexcept {
  end_streak();
  last_heartbeat_ = fb.heartbeat;
  last_session_ = fb.session;
  ever_fresh_ = true;
  bump(fresh_);
  plant_heartbeat_.store(fb.heartbeat, std::memory_order_relaxed);
  plant_session_.store(fb.session, std::memory_order_relaxed);
  plant_status_.store(fb.status, std::memory_order_relaxed);

  sample_.seq = fb.heartbeat;
  sample_.stamp_ns = fb.stamp_ns;
  sample_.q = fb.q;
  sample_.qd = fb.qd;
  sample_.tau = fb.tau;

  // Round trip, only for echoes of our own commands. The cycle count is recorded for every fresh
  // sample; the latencies once per command (the plant may apply one command twice).
  if (fb.cmd_session == session_ && fb.cmd_heartbeat != 0 && fb.cmd_heartbeat <= written_) {
    const std::uint64_t cycles = written_ - fb.cmd_heartbeat + 1U;
    bump(round_trip_cycles_[std::min<std::uint64_t>(cycles, kDelayBuckets) - 1U]);
    if (fb.cmd_heartbeat > last_echo_) {
      last_echo_ = fb.cmd_heartbeat;
      latency_.round_trip.record(now_ns - fb.cmd_stamp_ns);
      latency_.to_plant.record(fb.cmd_read_ns - fb.cmd_stamp_ns);
      latency_.plant_step.record(fb.stamp_ns - fb.cmd_read_ns);
      latency_.to_server.record(now_ns - fb.stamp_ns);
    }
  }
}

DriverResult ShmDriver::read(driver::JointState& out) noexcept {
  const std::int64_t now = rt::now_ns();
  bump(reads_);

  FeedbackMsg fb;
  std::uint32_t failed = 0;
  bool loaded = mapping_.image().feedback.load_bounded(fb, config_.read_attempts, &failed);
  add(retries_, static_cast<std::uint64_t>(failed));
  if (!loaded) {
    bump(busy_reads_);  // treated like a missed cycle below
  } else if (fb.session == 0) {
    loaded = false;  // never written: no plant has run yet (sessions are never 0)
  } else if (!checksum_ok(fb)) {
    bump(checksum_errors_);
    return finish_read(DriverResult::kReadFailed);
  }

  const bool fresh = loaded && (fb.heartbeat != last_heartbeat_ || fb.session != last_session_);
  if (fresh) {
    on_fresh(fb, now);
    set_connected(true);
    const bool sim_fault = (fb.status & kStatusSimFault) != 0;
    const bool ignoring_us = (fb.status & kStatusBraking) != 0 && fb.cmd_session == session_;
    if (sim_fault || ignoring_us) {
      bump(device_faults_);
      return finish_read(DriverResult::kDeviceFault);
    }
    out = sample_;
    return finish_read(DriverResult::kOk);
  }

  // No new sample this cycle.
  bump(missed_);
  ++stale_streak_;
  streak_pub_.store(stale_streak_, std::memory_order_relaxed);
  if (stale_streak_ > max_streak_.load(std::memory_order_relaxed)) {
    max_streak_.store(stale_streak_, std::memory_order_relaxed);
  }
  if (ever_fresh_ && stale_streak_ <= config_.stale_tolerance) {
    bump(bridged_);
    out = sample_;  // same seq: callers that need fresh data can tell
    return finish_read(DriverResult::kOk);
  }
  set_connected(false);
  return finish_read(DriverResult::kNotConnected);
}

DriverResult ShmDriver::write(const driver::JointCommand& cmd) noexcept {
  CommandMsg msg{};
  msg.heartbeat = ++written_;
  msg.session = session_;
  msg.stamp_ns = rt::now_ns();
  msg.cycle = cmd.seq;
  msg.control = kControlEnable;
  msg.mode = static_cast<std::uint8_t>(cmd.mode);
  msg.tool = cmd.tool != 0 ? 1 : 0;
  msg.qd = cmd.qd;
  msg.tau = cmd.tau;
  msg.tau_limit = cmd.tau_limit;
  seal(msg);
  mapping_.image().command.store(msg);
  bump(writes_);
  last_write_.store(DriverResult::kOk, std::memory_order_relaxed);
  return DriverResult::kOk;
}

bool ShmDriver::read_scene(SceneMsg& out) const noexcept {
  SceneMsg msg{};
  if (!mapping_.image().scene.load_bounded(msg, config_.read_attempts) || msg.session == 0 ||
      !checksum_ok(msg) || msg.num_items > kMaxSceneItems) {
    return false;
  }
  out = msg;
  return true;
}

driver::DriverStatus ShmDriver::status() const noexcept {
  driver::DriverStatus s;
  s.connected = connected_.load(std::memory_order_relaxed);
  s.last_read = last_read_.load(std::memory_order_relaxed);
  s.last_write = last_write_.load(std::memory_order_relaxed);
  s.reads = reads_.load(std::memory_order_relaxed);
  s.read_errors = read_errors_.load(std::memory_order_relaxed);
  s.writes = writes_.load(std::memory_order_relaxed);
  s.write_errors = 0;
  return s;
}

ShmLinkStats ShmDriver::link_stats() const noexcept {
  ShmLinkStats s;
  s.fresh_samples = fresh_.load(std::memory_order_relaxed);
  s.missed_cycles = missed_.load(std::memory_order_relaxed);
  s.bridged_cycles = bridged_.load(std::memory_order_relaxed);
  s.plant_lost_events = lost_events_.load(std::memory_order_relaxed);
  s.checksum_errors = checksum_errors_.load(std::memory_order_relaxed);
  s.busy_reads = busy_reads_.load(std::memory_order_relaxed);
  s.seqlock_retries = retries_.load(std::memory_order_relaxed);
  s.device_fault_reads = device_faults_.load(std::memory_order_relaxed);
  s.current_stale_streak = streak_pub_.load(std::memory_order_relaxed);
  s.max_stale_streak = max_streak_.load(std::memory_order_relaxed);
  for (std::size_t i = 0; i < kStreakBuckets; ++i) {
    s.stale_streaks[i] = streaks_[i].load(std::memory_order_relaxed);
  }
  for (std::size_t i = 0; i < kDelayBuckets; ++i) {
    s.round_trip_cycles[i] = round_trip_cycles_[i].load(std::memory_order_relaxed);
  }
  s.commands_written = writes_.load(std::memory_order_relaxed);
  s.plant_heartbeat = plant_heartbeat_.load(std::memory_order_relaxed);
  s.plant_session = plant_session_.load(std::memory_order_relaxed);
  s.plant_status = plant_status_.load(std::memory_order_relaxed);
  return s;
}

}  // namespace rcs::fieldbus
