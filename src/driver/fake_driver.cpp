#include "rcs/driver/fake_driver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "rcs/rt/clock.hpp"

namespace rcs::driver {
namespace {

// Single-writer counter increment: relaxed load + store, no locked read-modify-write.
void bump(std::atomic<std::uint64_t>& counter) noexcept {
  counter.store(counter.load(std::memory_order_relaxed) + 1U, std::memory_order_relaxed);
}

}  // namespace

const char* to_string(DriverResult result) noexcept {
  switch (result) {
    case DriverResult::kOk:
      return "ok";
    case DriverResult::kNotConnected:
      return "not_connected";
    case DriverResult::kReadFailed:
      return "read_failed";
    case DriverResult::kWriteFailed:
      return "write_failed";
    case DriverResult::kStale:
      return "stale";
    case DriverResult::kDeviceFault:
      return "device_fault";
  }
  return "unknown";
}

const char* to_string(CommandMode mode) noexcept {
  switch (mode) {
    case CommandMode::kVelocity:
      return "velocity";
    case CommandMode::kTorque:
      return "torque";
  }
  return "unknown";
}

void FakeDriverConfig::validate() const {
  if (!(dt_s > 0.0) || !std::isfinite(dt_s)) {
    throw std::invalid_argument("FakeDriver: dt_s must be positive");
  }
  if (max_substeps == 0) {
    throw std::invalid_argument("FakeDriver: max_substeps must be >= 1");
  }
  if (!(velocity_gain > 0.0) || !(velocity_gain * dt_s < 1.0)) {
    throw std::invalid_argument("FakeDriver: need velocity_gain > 0 and velocity_gain * dt_s < 1");
  }
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    if (!(inertia[i] > 0.0) || !std::isfinite(inertia[i])) {
      throw std::invalid_argument("FakeDriver: inertia of joint " + std::to_string(i) +
                                  " must be positive");
    }
    if (!(tau_max[i] >= 0.0) || !std::isfinite(tau_max[i])) {
      throw std::invalid_argument("FakeDriver: tau_max of joint " + std::to_string(i) +
                                  " must be >= 0");
    }
    if (!std::isfinite(q0[i])) {
      throw std::invalid_argument("FakeDriver: q0 must be finite");
    }
  }
}

FakeDriver::FakeDriver(FakeDriverConfig config) : config_(config) {
  config_.validate();
  plant_.q = config_.q0;
  plant_.stamp_ns = rt::now_ns();
  published_.store(plant_);
  published_cmd_.store(command_);
}

void FakeDriver::step(double dt) noexcept {
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const double inertia = config_.inertia[i];
    double tau = 0.0;
    if (command_.mode == CommandMode::kVelocity) {
      tau = inertia * config_.velocity_gain * (command_.qd[i] - plant_.qd[i]);
    } else {
      tau = command_.tau[i];
    }
    const double limit = std::clamp(command_.tau_limit[i], 0.0, config_.tau_max[i]);
    tau = std::isfinite(tau) ? std::clamp(tau, -limit, limit) : 0.0;
    plant_.tau[i] = tau;
    plant_.qd[i] += tau / inertia * dt;  // semi-implicit Euler: velocity first,
    plant_.q[i] += plant_.qd[i] * dt;    // then position with the new velocity
  }
}

DriverResult FakeDriver::read(JointState& out) noexcept {
  const std::int64_t delay = read_delay_ns_.load(std::memory_order_relaxed);
  if (delay > 0) {
    const std::int64_t until = rt::now_ns() + delay;
    while (rt::now_ns() < until) {
    }
  }
  const std::int64_t now = rt::now_ns();
  if (config_.clock == PlantClock::kFixedStep) {
    step(config_.dt_s);
  } else if (last_read_ns_ == 0) {
    step(config_.dt_s);  // first read: one nominal step
  } else if (now > last_read_ns_) {
    const double elapsed = static_cast<double>(now - last_read_ns_) * 1e-9;
    const double wanted = std::ceil(elapsed / config_.dt_s);
    const double max_steps = static_cast<double>(config_.max_substeps);
    const double n = std::min(wanted, max_steps);
    const double h = wanted > max_steps ? config_.dt_s : elapsed / n;
    for (int k = 0; k < static_cast<int>(n); ++k) {
      step(h);
    }
  }
  last_read_ns_ = now;
  ++plant_.seq;
  plant_.stamp_ns = now;
  published_.store(plant_);
  bump(reads_);
  if (read_error_.load(std::memory_order_relaxed)) {
    bump(read_errors_);
    last_read_.store(DriverResult::kReadFailed, std::memory_order_relaxed);
    return DriverResult::kReadFailed;
  }
  out = plant_;
  last_read_.store(DriverResult::kOk, std::memory_order_relaxed);
  return DriverResult::kOk;
}

DriverResult FakeDriver::write(const JointCommand& cmd) noexcept {
  bump(writes_);
  if (write_error_.load(std::memory_order_relaxed)) {
    bump(write_errors_);
    last_write_.store(DriverResult::kWriteFailed, std::memory_order_relaxed);
    return DriverResult::kWriteFailed;
  }
  command_ = cmd;
  published_cmd_.store(command_);
  last_write_.store(DriverResult::kOk, std::memory_order_relaxed);
  return DriverResult::kOk;
}

DriverStatus FakeDriver::status() const noexcept {
  DriverStatus s;
  s.connected = true;
  s.last_read = last_read_.load(std::memory_order_relaxed);
  s.last_write = last_write_.load(std::memory_order_relaxed);
  s.reads = reads_.load(std::memory_order_relaxed);
  s.read_errors = read_errors_.load(std::memory_order_relaxed);
  s.writes = writes_.load(std::memory_order_relaxed);
  s.write_errors = write_errors_.load(std::memory_order_relaxed);
  return s;
}

}  // namespace rcs::driver
