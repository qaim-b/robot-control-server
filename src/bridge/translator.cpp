#include "rcs/bridge/translator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>
#include <variant>

namespace rcs::bridge {

namespace {

using api::RobotMode;
using std::chrono::duration;
using std::chrono::duration_cast;

constexpr std::size_t kMaxRememberedJobs = 256;
// A mode change to ESTOP this soon after the bridge sent an EStop is the bridge's own.
constexpr auto kOwnEStopWindow = std::chrono::seconds(2);

std::string_view mode_name(RobotMode m) noexcept {
  switch (m) {
    case RobotMode::kIdle:
      return "idle";
    case RobotMode::kPlanning:
      return "planning";
    case RobotMode::kMoving:
      return "moving";
    case RobotMode::kStopping:
      return "stopping";
    case RobotMode::kFault:
      return "fault";
    case RobotMode::kEStop:
      return "estop";
    case RobotMode::kRecovering:
      return "recovering";
  }
  return "unknown";
}

std::string_view phase_name(RobotMode m) noexcept {
  switch (m) {
    case RobotMode::kPlanning:
      return "Planning";
    case RobotMode::kMoving:
      return "Moving";
    case RobotMode::kStopping:
      return "Stopping";
    case RobotMode::kEStop:
      return "Braking";
    case RobotMode::kFault:
      return "Faulted";
    case RobotMode::kRecovering:
      return "Recovering";
    case RobotMode::kIdle:
      return "Finishing";
  }
  return "Unknown";
}

Clock::duration period(double hz) {
  if (!(hz > 0.0) || !std::isfinite(hz)) hz = 1.0;
  return duration_cast<Clock::duration>(duration<double>(1.0 / hz));
}

std::string job_label(std::uint64_t id) {
  return "J" + std::to_string(id);
}

std::string_view viewer_code(api::ErrorCode c) noexcept {
  switch (c) {
    case api::ErrorCode::kBusy:
      return live::code::kBusy;
    case api::ErrorCode::kInvalidArgument:
      return live::code::kInvalidArgument;
    case api::ErrorCode::kRejected:
      return live::code::kRejected;
    default:
      // UNKNOWN_COMMAND, BAD_SCHEMA_VERSION, MALFORMED, ID_REUSED, INTERNAL: the bridge built a
      // request the controller could not take, or the controller failed. Not the viewer's fault.
      return live::code::kInternal;
  }
}

std::size_t index(live::Cmd c) noexcept {
  return static_cast<std::size_t>(c);
}

}  // namespace

Translator::Translator(TranslatorConfig config, TranslatorSink& sink, BridgeMetrics& metrics)
    : cfg_(std::move(config)),
      sink_(sink),
      metrics_(metrics),
      stream_period_(period(cfg_.stream_hz)),
      status_period_(period(cfg_.status_hz)) {}

double Translator::timeline(std::uint64_t timestamp_ns) const {
  if (timestamp_ns <= epoch_ns_) return 0.0;
  return static_cast<double>(timestamp_ns - epoch_ns_) * 1e-9;
}

double Translator::server_time(Clock::time_point now) const {
  if (!latest_) return 0.0;
  const double since = duration<double>(now - latest_rx_).count();
  return timeline(latest_->timestamp_ns) + std::max(0.0, since);
}

bool Translator::stale(Clock::time_point now) const {
  return !latest_ || now - latest_rx_ > cfg_.stale_after;
}

std::optional<api::RobotMode> Translator::mode() const {
  if (!latest_) return std::nullopt;
  return latest_->mode;
}

bool Translator::job_running() const {
  if (settling_job_) return true;
  return std::any_of(inflight_.begin(), inflight_.end(),
                     [](const Pending& p) { return p.cmd == live::Cmd::kSendJob; });
}

void Translator::viewer_opened(ViewerId viewer, Clock::time_point now) {
  if (viewers_++ == 0) next_heartbeat_ = now;  // the first viewer: a Ping at the next tick
  sink_.send(viewer, live::hello(cfg_.hello), MessageClass::kReliable);
  send_status(MessageClass::kReliable, viewer);
}

void Translator::viewer_closed(ViewerId viewer) {
  if (viewers_ > 0) --viewers_;
  for (Pending& p : inflight_) {
    std::erase_if(p.waiters, [viewer](const Waiter& w) { return w.viewer == viewer; });
  }
}

void Translator::on_viewer_messages(std::span<const Incoming> batch, Clock::time_point now) {
  struct Parsed {
    const Incoming* in;
    std::variant<live::Command, live::CommandError> r;
  };
  std::vector<Parsed> parsed;
  parsed.reserve(batch.size());
  for (const Incoming& in : batch) {
    if (in.binary) {
      parsed.push_back({&in, live::CommandError{{},
                                                {},
                                                live::code::kMalformed,
                                                "binary frames are not part of the protocol; "
                                                "send JSON text"}});
    } else {
      parsed.push_back({&in, live::parse_command(in.text)});
    }
  }
  // Two passes: every emergency stop in the batch first, then the rest in arrival order.
  for (int pass = 0; pass < 2; ++pass) {
    for (const Parsed& p : parsed) {
      const auto* c = std::get_if<live::Command>(&p.r);
      const bool estop = c != nullptr && c->cmd == live::Cmd::kEStop;
      if (estop != (pass == 0)) continue;
      if (c == nullptr) {
        sink_.send(p.in->viewer, live::error(std::get<live::CommandError>(p.r)),
                   MessageClass::kReliable);
        continue;
      }
      handle(*c, Waiter{p.in->viewer, c->id, p.in->received}, now);
    }
  }
}

void Translator::handle(const live::Command& c, const Waiter& w, Clock::time_point now) {
  using live::Cmd;
  if (c.cmd == Cmd::kEStop) {
    // Never gated. An EStop already on its way answers this one too.
    for (Pending& p : inflight_) {
      if (p.cmd == Cmd::kEStop) {
        p.waiters.push_back(w);
        return;
      }
    }
    forward(Cmd::kEStop, api::EStop{}, Channel::kEStop, w, {}, now);
    return;
  }

  std::size_t box = cfg_.hello.items.size();
  if (c.cmd == Cmd::kSendJob) {
    const auto& items = cfg_.hello.items;
    box = static_cast<std::size_t>(std::find(items.begin(), items.end(), c.item) - items.begin());
    if (box == items.size()) {
      std::string known = items.empty() ? std::string("none") : items.front();
      if (items.size() > 1) known += (items.size() > 2 ? " ... " : ", ") + items.back();
      answer_error(
          w, c.cmd, live::code::kInvalidArgument,
          "args.item must be one of the scene's items (" + known + "), got \"" + c.item + "\"",
          false, now);
      return;
    }
  }
  if (stale(now)) {
    answer_error(w, c.cmd, live::code::kUnavailable,
                 "no state from the controller (" + cfg_.api_endpoint + "); is it running?", false,
                 now);
    return;
  }
  const RobotMode m = latest_->mode;
  const std::string state(mode_name(m));
  switch (c.cmd) {
    case Cmd::kSendJob:
      if (job_running() || m == RobotMode::kPlanning || m == RobotMode::kMoving ||
          m == RobotMode::kStopping) {
        answer_error(w, c.cmd, live::code::kBusy, "a job is running (state " + state + ")", false,
                     now);
      } else if (m != RobotMode::kIdle) {
        answer_error(w, c.cmd, live::code::kRejected, "state is " + state + "; send reset first",
                     false, now);
      } else {
        forward(c.cmd, api::PickPlace{static_cast<std::uint32_t>(box)}, Channel::kCommands, w,
                c.item, now);
      }
      return;
    case Cmd::kStop:
      if (m == RobotMode::kPlanning || m == RobotMode::kMoving || job_running()) {
        forward(c.cmd, api::Stop{}, Channel::kCommands, w, {}, now);
      } else {
        answer_error(w, c.cmd, live::code::kRejected, "nothing to stop (state " + state + ")",
                     false, now);
      }
      return;
    case Cmd::kReset:
      if (m == RobotMode::kIdle) {
        answer_ack(w, c.cmd, {}, false, now);  // FORMAT.md 3.2: a no-op ack in idle
      } else if (m == RobotMode::kEStop || m == RobotMode::kFault) {
        double fastest = 0.0;
        for (double v : latest_->qd) fastest = std::max(fastest, std::abs(v));
        if (fastest > cfg_.still_qd) {
          char buf[96];
          std::snprintf(buf, sizeof buf, "the arm is still moving (max |qd| %.3f rad/s)", fastest);
          answer_error(w, c.cmd, live::code::kRejected, buf, false, now);
        } else {
          forward(c.cmd, api::Reset{}, Channel::kCommands, w, {}, now);
        }
      } else {
        answer_error(w, c.cmd, live::code::kRejected,
                     "reset is for estop or fault (state " + state + ")", false, now);
      }
      return;
    case Cmd::kEStop:
      return;  // handled above
  }
}

void Translator::forward(live::Cmd cmd, const api::Command& api_cmd, Channel ch, const Waiter& w,
                         const std::string& item, Clock::time_point now) {
  if (inflight_.size() >= cfg_.max_inflight) {
    answer_error(w, cmd, live::code::kBusy, "too many commands waiting for the controller", false,
                 now);
    return;
  }
  api::Request req;
  req.id = next_api_id_++;
  req.command = api_cmd;
  Pending p;
  p.api_id = req.id;
  p.channel = ch;
  p.cmd = cmd;
  api::encode_request(req, p.bytes);
  p.waiters.push_back(w);
  p.attempts = 1;
  p.deadline = now + cfg_.request_timeout;
  p.t_sent = server_time(now);
  p.mode_was_estop = latest_ && latest_->mode == RobotMode::kEStop;
  p.item = item;
  if (cmd == live::Cmd::kEStop) {
    last_estop_sent_ = now;
    estop_sent_ever_ = true;
  }
  if (!sink_.send_request(ch, p.bytes)) {
    metrics_.api_send_failures.inc();
    answer_error(w, cmd, live::code::kUnavailable,
                 "not connected to the controller (" + cfg_.api_endpoint + ")", false, now);
    return;
  }
  inflight_.push_back(std::move(p));
}

void Translator::answer_ack(const Waiter& w, live::Cmd cmd, const std::optional<std::string>& job,
                            bool forwarded, Clock::time_point now) {
  sink_.send(w.viewer, live::ack(w.id, cmd, job), MessageClass::kReliable);
  metrics_.commands_ack[index(cmd)]->inc();
  if (forwarded) {
    metrics_.command_latency[index(cmd)]->observe_ns(
        duration_cast<std::chrono::nanoseconds>(now - w.received).count());
  }
}

void Translator::answer_error(const Waiter& w, live::Cmd cmd, std::string_view code,
                              std::string message, bool forwarded, Clock::time_point now) {
  sink_.send(w.viewer, live::error(w.id, std::string(live::to_string(cmd)), code, message),
             MessageClass::kReliable);
  metrics_.commands_error[index(cmd)]->inc();
  if (forwarded) {
    metrics_.command_latency[index(cmd)]->observe_ns(
        duration_cast<std::chrono::nanoseconds>(now - w.received).count());
  }
}

void Translator::on_reply(Channel channel, api::ByteView bytes, Clock::time_point now) {
  auto d = api::decode_reply(bytes);
  if (!d || !d.value->id) {
    metrics_.api_stale_replies.inc();
    return;
  }
  const std::uint64_t id = *d.value->id;
  if (id >= kHeartbeatIdBase) {
    metrics_.heartbeat_replies.inc();  // a heartbeat Ping: nothing waits for it
    return;
  }
  const auto it = std::find_if(inflight_.begin(), inflight_.end(), [&](const Pending& p) {
    return p.api_id == id && p.channel == channel;
  });
  if (it == inflight_.end()) {
    metrics_.api_stale_replies.inc();  // e.g. a reply to an attempt we already gave up on
    return;
  }
  Pending p = std::move(*it);
  inflight_.erase(it);
  complete(p, *d.value, now);
}

void Translator::complete(Pending& p, const api::Reply& reply, Clock::time_point now) {
  using live::Cmd;
  if (reply.code != api::ErrorCode::kOk) {
    const std::string_view code = viewer_code(reply.code);
    std::string message = reply.message;
    if (code == live::code::kInternal) {
      message = "controller replied " + std::string(api::to_string(reply.code)) +
                (reply.message.empty() ? "" : ": " + reply.message);
    } else if (message.empty()) {
      message = std::string(api::to_string(reply.code));
    }
    for (const Waiter& w : p.waiters) answer_error(w, p.cmd, code, message, true, now);
    return;
  }
  std::optional<std::string> job;
  if (p.cmd == Cmd::kSendJob) {
    std::uint64_t job_id = 0;
    if (const auto* a = std::get_if<api::JobAccepted>(&reply.result)) job_id = a->job_id;
    job = job_label(job_id);
    job_items_[job_id] = p.item;
    job_order_.push_back(job_id);
    while (job_order_.size() > kMaxRememberedJobs) {
      job_items_.erase(job_order_.front());
      job_order_.pop_front();
    }
    settling_job_ = job_id;
    settling_until_ = now + cfg_.job_settle;
  }
  // The stop event marks the moment the stop was commanded (FORMAT.md 3.1, "event"); the viewer
  // measures the stopping time and distance from there.
  if (p.cmd == Cmd::kStop) {
    sink_.broadcast(live::event(p.t_sent, "stop", "Stop"), MessageClass::kReliable);
  } else if (p.cmd == Cmd::kEStop && !p.mode_was_estop) {
    sink_.broadcast(live::event(p.t_sent, "stop", "Emergency stop"), MessageClass::kReliable);
  }
  for (const Waiter& w : p.waiters) answer_ack(w, p.cmd, job, true, now);
}

void Translator::on_state(const api::RobotStateSnapshot& s, Clock::time_point now) {
  metrics_.states_received.inc();
  if (latest_) {
    if (s.sequence == latest_->sequence) return;  // the same sample again
    if (s.sequence < latest_->sequence || s.timestamp_ns < epoch_ns_) {
      // The controller restarted: start a new timeline (t goes back, viewers clear history).
      epoch_ns_ = s.timestamp_ns;
      have_streamed_ = false;
      streamed_seq_ = 0;
      streamed_t_ = -1.0;
      settling_job_.reset();
      job_items_.clear();
      job_order_.clear();
      last_mode_.reset();
    }
  } else {
    epoch_ns_ = s.timestamp_ns;
  }
  latest_ = s;
  latest_rx_ = now;
  offline_ = false;
  if (settling_job_ &&
      (s.job_id == *settling_job_ || s.mode == RobotMode::kEStop || s.mode == RobotMode::kFault)) {
    settling_job_.reset();
  }
  if (last_mode_ && *last_mode_ != s.mode) {
    const double t = timeline(s.timestamp_ns);
    if (s.mode == RobotMode::kEStop &&
        !(estop_sent_ever_ && now - last_estop_sent_ < kOwnEStopWindow)) {
      sink_.broadcast(live::event(t, "stop", "Emergency stop (not sent from a viewer)"),
                      MessageClass::kReliable);
    } else if (s.mode == RobotMode::kFault) {
      sink_.broadcast(live::event(t, "fault", "Fault, code " + std::to_string(s.fault_code)),
                      MessageClass::kReliable);
    }
  }
  last_mode_ = s.mode;
  check_status_change();
}

std::string Translator::status_text() const {
  const double t = latest_ ? timeline(latest_->timestamp_ns) : 0.0;
  if (offline_) {
    return live::status(t, "offline", std::nullopt,
                        "no state from the controller (" + cfg_.api_endpoint + ")");
  }
  std::optional<live::JobInfo> job;
  if (latest_->job_id != 0) {
    const auto it = job_items_.find(latest_->job_id);
    job = live::JobInfo{job_label(latest_->job_id),
                        it != job_items_.end() ? it->second : "another client's job",
                        std::string(phase_name(latest_->mode))};
  }
  std::optional<std::string> fault;
  if (latest_->fault_code != 0) fault = "fault code " + std::to_string(latest_->fault_code);
  return live::status(t, mode_name(latest_->mode), job, fault);
}

void Translator::check_status_change() {
  // Everything in a status except t.
  std::string key = offline_ ? std::string("offline") : std::string(mode_name(latest_->mode));
  if (!offline_) {
    key += '|' + std::to_string(latest_->job_id) + '|' + std::to_string(latest_->fault_code);
  }
  if (key == last_status_key_) return;
  last_status_key_ = std::move(key);
  send_status(MessageClass::kReliable);
}

void Translator::send_status(MessageClass cls, std::optional<ViewerId> to) {
  const std::string text = status_text();
  if (to) {
    sink_.send(*to, text, cls);
  } else {
    sink_.broadcast(text, cls);
  }
}

void Translator::stream_state() {
  if (!latest_ || offline_) return;
  const double t = timeline(latest_->timestamp_ns);
  if (have_streamed_ && (latest_->sequence <= streamed_seq_ || t <= streamed_t_)) return;
  const std::size_t n_items = cfg_.hello.item_bodies.size();
  if (n_items > 0 && latest_->num_items < n_items) {
    if (latest_->sequence != items_missing_seq_) {
      metrics_.states_without_items.inc();
      items_missing_seq_ = latest_->sequence;
    }
    return;
  }
  Ur5eKinematics::compute(latest_->q, fk_);
  // q and -q are the same rotation; keep each body's sign continuous so a viewer can interpolate
  // between consecutive frames (as the recorded bundles do).
  for (std::size_t i = 0; i < Ur5eKinematics::kNumBodies; ++i) {
    auto& o = fk_.bodies[i].orientation;
    if (have_streamed_ && last_quat_[i].coeffs().dot(o.coeffs()) < 0.0) o.coeffs() *= -1.0;
    last_quat_[i] = o;
  }
  for (std::size_t i = 0; i < n_items; ++i) {
    live::ItemPose p = latest_->items[i];
    const live::ItemPose& last = items_[i];
    const double dot = last[3] * p[3] + last[4] * p[4] + last[5] * p[5] + last[6] * p[6];
    if (have_streamed_ && dot < 0.0) {
      for (std::size_t k = 3; k < 7; ++k) p[k] = -p[k];
    }
    items_[i] = p;
  }
  live::StateFrame f;
  f.t = t;
  f.seq = latest_->sequence;
  f.fk = &fk_;
  f.items = std::span<const live::ItemPose>(items_.data(), n_items);
  f.q = latest_->q;
  f.qd = latest_->qd;
  f.tau = latest_->tau;
  sink_.broadcast(live::state(f), MessageClass::kStream);
  metrics_.states_streamed.inc();
  have_streamed_ = true;
  streamed_seq_ = latest_->sequence;
  streamed_t_ = t;
}

void Translator::send_heartbeat(Clock::time_point now) {
  (void)now;
  api::Request req;
  req.id = next_heartbeat_id_++;
  req.command = api::Ping{};
  api::Bytes bytes;
  api::encode_request(req, bytes);
  if (sink_.send_request(Channel::kCommands, bytes)) {
    metrics_.heartbeats_sent.inc();
  } else {
    metrics_.api_send_failures.inc();
  }
}

void Translator::on_tick(Clock::time_point now) {
  if (stale(now) != offline_) {
    offline_ = !offline_;
    check_status_change();
  }

  for (auto it = inflight_.begin(); it != inflight_.end();) {
    if (now < it->deadline) {
      ++it;
      continue;
    }
    if (it->attempts < cfg_.request_attempts) {
      // Same bytes, same id: if the first one did arrive, the server answers from its cache.
      ++it->attempts;
      it->deadline = now + cfg_.request_timeout;
      metrics_.api_retries.inc();
      if (!sink_.send_request(it->channel, it->bytes)) metrics_.api_send_failures.inc();
      ++it;
      continue;
    }
    metrics_.api_timeouts.inc();
    Pending p = std::move(*it);
    it = inflight_.erase(it);
    const std::string message = "no reply from the controller (" + cfg_.api_endpoint + ") after " +
                                std::to_string(p.attempts) + " attempts of " +
                                std::to_string(cfg_.request_timeout.count()) + " ms";
    for (const Waiter& w : p.waiters) {
      answer_error(w, p.cmd, live::code::kUnavailable, message, false, now);
    }
  }

  if (settling_job_ && now >= settling_until_) settling_job_.reset();

  if (cfg_.heartbeat.count() > 0 && viewers_ > 0 && now >= next_heartbeat_) {
    send_heartbeat(now);
    next_heartbeat_ += cfg_.heartbeat;
    if (next_heartbeat_ <= now) next_heartbeat_ = now + cfg_.heartbeat;
  }

  if (now >= next_stream_) {
    stream_state();
    next_stream_ += stream_period_;
    if (next_stream_ <= now) next_stream_ = now + stream_period_;  // fell behind: skip ticks
  }
  if (now >= next_status_) {
    send_status(MessageClass::kStream);
    next_status_ += status_period_;
    if (next_status_ <= now) next_status_ = now + status_period_;
  }
}

Clock::time_point Translator::next_deadline() const {
  Clock::time_point d = std::min(next_stream_, next_status_);
  for (const Pending& p : inflight_) d = std::min(d, p.deadline);
  if (settling_job_) d = std::min(d, settling_until_);
  if (cfg_.heartbeat.count() > 0 && viewers_ > 0) d = std::min(d, next_heartbeat_);
  if (latest_ && !offline_) {
    d = std::min(
        d, latest_rx_ + duration_cast<Clock::duration>(cfg_.stale_after) + Clock::duration(1));
  }
  return d;
}

}  // namespace rcs::bridge
