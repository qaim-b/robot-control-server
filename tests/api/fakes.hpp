// Test doubles for the backend interfaces, and a helper to hand-build msgpack messages.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <msgpack.hpp>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "rcs/api/backend.hpp"
#include "rcs/api/codec.hpp"

// 1 in ASan and TSan builds (gcc defines __SANITIZE_*__, clang has __has_feature). Timing bounds
// that only make sense at full speed are relaxed or skipped there.
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define RCS_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
#define RCS_SANITIZED 1
#endif
#endif
#ifndef RCS_SANITIZED
#define RCS_SANITIZED 0
#endif

namespace rcs::api::test {

// Records every call. Behaviour switches are atomics so a test thread can flip them while the
// API thread is calling in.
class FakeSink : public CommandSink {
 public:
  std::atomic<int> submits{0}, stops{0}, estops{0}, resets{0}, payloads{0}, heartbeats{0};
  std::atomic<bool> busy{false};    // submit() returns busy
  std::atomic<bool> reject{false};  // submit() returns invalid("rejected by fake")
  std::atomic<bool> throws{false};  // submit() throws
  std::atomic<std::uint64_t> next_job{100};

  SubmitResult submit(const MotionCommand& cmd) override {
    ++submits;
    {
      std::lock_guard lock(mu_);
      received_.push_back(cmd);
    }
    if (throws) throw std::runtime_error("fake sink exploded");
    if (busy) return SubmitResult::busy();
    if (reject) return SubmitResult::invalid("rejected by fake");
    return SubmitResult::accepted(next_job++);
  }
  SubmitResult stop() override {
    ++stops;
    return SubmitResult::accepted();
  }
  SubmitResult estop() override {
    ++estops;
    return SubmitResult::accepted();
  }
  SubmitResult reset() override {
    ++resets;
    return SubmitResult::accepted();
  }
  void heartbeat() override { ++heartbeats; }
  SubmitResult set_payload(const SetPayload& p) override {
    ++payloads;
    std::lock_guard lock(mu_);
    last_payload_ = p;
    return SubmitResult::accepted();
  }

  std::vector<MotionCommand> received() const {
    std::lock_guard lock(mu_);
    return received_;
  }
  SetPayload last_payload() const {
    std::lock_guard lock(mu_);
    return last_payload_;
  }

 private:
  mutable std::mutex mu_;
  std::vector<MotionCommand> received_;
  SetPayload last_payload_;
};

class FakeState : public StateSource {
 public:
  RobotStateSnapshot snapshot() const override {
    RobotStateSnapshot s;
    s.sequence = ++calls_;
    s.timestamp_ns = 1'000'000ULL * s.sequence;
    s.mode = RobotMode::kMoving;
    s.job_id = 7;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      s.q[i] = 0.1 * static_cast<double>(i);
      s.qd[i] = -0.01 * static_cast<double>(i);
      s.tau[i] = 1.5 * static_cast<double>(i);
    }
    return s;
  }
  std::uint64_t calls() const { return calls_.load(); }

 private:
  mutable std::atomic<std::uint64_t> calls_{0};
};

// Hand-built msgpack, for messages our encoder would never produce.
class Msg {
 public:
  Msg& map(std::uint32_t n) {
    pk().pack_map(n);
    return *this;
  }
  Msg& array(std::uint32_t n) {
    pk().pack_array(n);
    return *this;
  }
  Msg& str(std::string_view s) {
    pk().pack_str(static_cast<std::uint32_t>(s.size()));
    pk().pack_str_body(s.data(), static_cast<std::uint32_t>(s.size()));
    return *this;
  }
  Msg& u(std::uint64_t v) {
    pk().pack_uint64(v);
    return *this;
  }
  Msg& i(std::int64_t v) {
    pk().pack_int64(v);
    return *this;
  }
  Msg& d(double v) {
    pk().pack_double(v);
    return *this;
  }
  Msg& nil() {
    pk().pack_nil();
    return *this;
  }
  Msg& raw(std::string_view bytes) {
    buf_.write(bytes.data(), bytes.size());
    return *this;
  }
  Bytes bytes() const {
    const auto* p = reinterpret_cast<const std::uint8_t*>(buf_.data());
    return Bytes(p, p + buf_.size());
  }

 private:
  // A fresh packer per call: it only holds a pointer to buf_, which must not dangle after a move.
  msgpack::packer<msgpack::sbuffer> pk() { return msgpack::packer<msgpack::sbuffer>(buf_); }
  msgpack::sbuffer buf_;
};

// The common header of a request map: {schema_version: 1, id: <id>, cmd: <cmd>, ...}
inline Msg request_header(std::uint32_t entries, std::uint64_t id, std::string_view cmd,
                          std::uint64_t version = kSchemaVersion) {
  Msg m;
  m.map(entries).str("schema_version").u(version).str("id").u(id).str("cmd").str(cmd);
  return m;
}

inline Bytes encode(std::uint64_t id, const Command& cmd) {
  Request r;
  r.id = id;
  r.command = cmd;
  return encode_request(r);
}

inline MoveJ valid_movej(double offset = 0.0) {
  MoveJ m;
  m.q << 0.1 + offset, -1.2, 1.4, -0.3, 0.2, 0.0;
  m.speed_scale = 0.5;
  return m;
}

}  // namespace rcs::api::test
