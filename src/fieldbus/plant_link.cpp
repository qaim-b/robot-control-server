#include "rcs/fieldbus/plant_link.hpp"

#include <unistd.h>

#include <stdexcept>
#include <utility>

#include "rcs/rt/clock.hpp"

namespace rcs::fieldbus {
namespace {

template <typename T>
void add(std::atomic<T>& counter, T delta) noexcept {
  counter.store(counter.load(std::memory_order_relaxed) + delta, std::memory_order_relaxed);
}
void bump(std::atomic<std::uint64_t>& counter) noexcept {
  add(counter, std::uint64_t{1});
}

}  // namespace

void PlantLinkConfig::validate() const {
  validate_shm_name(shm_name);
  if (read_attempts == 0) {
    throw std::invalid_argument("PlantLink: read_attempts must be >= 1");
  }
  if (writer_check.count() < 0) {
    throw std::invalid_argument("PlantLink: writer_check must be >= 0");
  }
}

PlantLink::PlantLink(PlantLinkConfig config)
    : config_((config.validate(), std::move(config))),
      mapping_(ImageMapping::create_or_reuse(config_.shm_name)),
      session_(new_session_id()) {
  ProcessImage& img = mapping_.image();
  if (feedback_writer_alive(img, config_.writer_check)) {
    throw std::runtime_error("PlantLink: another plant is writing feedback to " + config_.shm_name);
  }
  img.header.plant_pid.store(::getpid(), std::memory_order_relaxed);
  img.header.plant_attaches.fetch_add(1, std::memory_order_relaxed);
  // Baseline: a command already in the image may be left over from a dead server; only a
  // heartbeat that moves on from here counts as fresh.
  CommandMsg cmd{};
  if (img.command.load_bounded(cmd, 64)) {
    last_heartbeat_ = cmd.heartbeat;
    last_session_ = cmd.session;
  }
}

PlantLink::~PlantLink() {
  if (config_.unlink_on_exit) {
    SharedMemory::unlink(config_.shm_name);
  }
}

CommandInput PlantLink::read_command() noexcept {
  CommandInput in;
  in.read_ns = rt::now_ns();
  bump(reads_);

  CommandMsg msg;
  std::uint32_t failed = 0;
  bool loaded = mapping_.image().command.load_bounded(msg, config_.read_attempts, &failed);
  add(retries_, static_cast<std::uint64_t>(failed));
  if (!loaded) {
    bump(busy_reads_);
  } else if (msg.session == 0) {
    loaded = false;  // never written: no server has attached yet (sessions are never 0)
  } else if (!checksum_ok(msg)) {
    bump(checksum_errors_);
    loaded = false;  // never act on a corrupted command: treat it as a missed one
  }

  in.fresh = loaded && (msg.heartbeat != last_heartbeat_ || msg.session != last_session_);
  if (in.fresh) {
    if (msg.session != last_session_ || !ever_fresh_) {
      bump(sessions_);
      server_session_.store(msg.session, std::memory_order_relaxed);
    }
    last_heartbeat_ = msg.heartbeat;
    last_session_ = msg.session;
    current_ = msg;
    ever_fresh_ = true;
    stale_ = 0;
    bump(fresh_);
  } else {
    ++stale_;
    bump(stale_cycles_);
    if (stale_ > max_stale_.load(std::memory_order_relaxed)) {
      max_stale_.store(stale_, std::memory_order_relaxed);
    }
  }
  in.stale_cycles = stale_;

  const bool link = ever_fresh_ && stale_ <= config_.stale_tolerance;
  if (linked_ && !link) {
    bump(timeouts_);
  }
  if (link != linked_) {
    linked_ = link;
    linked_pub_.store(link, std::memory_order_relaxed);
  }

  in.cmd = current_;
  if (!link) {
    in.reason = kStatusServerTimeout;
  } else if ((current_.control & kControlEnable) == 0) {
    in.reason = kStatusDisabled;
  }
  in.apply = in.reason == 0;
  return in;
}

void PlantLink::write_feedback(FeedbackMsg& fb) noexcept {
  fb.session = session_;
  seal(fb);
  mapping_.image().feedback.store(fb);
  bump(written_);
}

void PlantLink::write_scene(SceneMsg& scene) noexcept {
  scene.session = session_;
  seal(scene);
  mapping_.image().scene.store(scene);
}

PlantLinkStats PlantLink::stats() const noexcept {
  PlantLinkStats s;
  s.reads = reads_.load(std::memory_order_relaxed);
  s.fresh_commands = fresh_.load(std::memory_order_relaxed);
  s.stale_cycles = stale_cycles_.load(std::memory_order_relaxed);
  s.server_timeouts = timeouts_.load(std::memory_order_relaxed);
  s.checksum_errors = checksum_errors_.load(std::memory_order_relaxed);
  s.busy_reads = busy_reads_.load(std::memory_order_relaxed);
  s.seqlock_retries = retries_.load(std::memory_order_relaxed);
  s.server_sessions = sessions_.load(std::memory_order_relaxed);
  s.max_stale_streak = max_stale_.load(std::memory_order_relaxed);
  s.server_link = linked_pub_.load(std::memory_order_relaxed);
  s.server_session = server_session_.load(std::memory_order_relaxed);
  s.feedback_written = written_.load(std::memory_order_relaxed);
  return s;
}

}  // namespace rcs::fieldbus
