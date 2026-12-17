#include "rcs/api/request_handler.hpp"

#include <time.h>

#include <exception>

namespace rcs::api {

namespace {

std::uint64_t monotonic_ns() noexcept {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000'000ULL +
         static_cast<std::uint64_t>(ts.tv_nsec);
}

constexpr std::memory_order kRelaxed = std::memory_order_relaxed;

}  // namespace

RequestHandler::RequestHandler(Config config, CommandSink& sink, StateSource& state)
    : config_(std::move(config)), sink_(sink), state_(state), cache_(config_.cache), clock_([] {
        return Clock::now();
      }) {}

void RequestHandler::finish(const Reply& reply, Bytes& reply_out) {
  encode_reply(reply, reply_out);
  replies_by_code_[static_cast<std::size_t>(reply.code)].fetch_add(1, kRelaxed);
}

void RequestHandler::make_error_reply(ErrorCode code, std::string_view message, Bytes& reply_out) {
  Reply r;
  r.code = code;
  r.message = std::string(message);
  finish(r, reply_out);
}

Reply RequestHandler::dispatch(const Request& req) {
  Reply r;
  r.id = req.id;
  const CommandType type = command_type(req.command);

  if (type == CommandType::kGetState) {
    state_reads_.fetch_add(1, kRelaxed);
    r.result = state_.snapshot();
    return r;
  }
  if (type == CommandType::kPing) {
    sink_.heartbeat();  // the client is alive: feeds the motion watchdog (M5)
    r.result = Pong{monotonic_ns()};
    return r;
  }

  SubmitResult sr;
  sink_calls_.fetch_add(1, kRelaxed);
  switch (type) {
    case CommandType::kMoveJ:
      sr = sink_.submit(MotionCommand{std::get<MoveJ>(req.command)});
      break;
    case CommandType::kMoveL:
      sr = sink_.submit(MotionCommand{std::get<MoveL>(req.command)});
      break;
    case CommandType::kPickPlace:
      sr = sink_.submit(MotionCommand{std::get<PickPlace>(req.command)});
      break;
    case CommandType::kRunJob:
      sr = sink_.submit(MotionCommand{std::get<RunJob>(req.command)});
      break;
    case CommandType::kStop:
      sr = sink_.stop();
      break;
    case CommandType::kEStop:
      sr = sink_.estop();
      break;
    case CommandType::kReset:
      sr = sink_.reset();
      break;
    case CommandType::kSetPayload:
      sr = sink_.set_payload(std::get<SetPayload>(req.command));
      break;
    case CommandType::kGetState:
    case CommandType::kPing:
      break;  // handled above
  }

  switch (sr.kind) {
    case SubmitResult::Kind::kAccepted:
      if (is_motion(type)) r.result = JobAccepted{sr.job_id};
      break;
    case SubmitResult::Kind::kBusy:
      r.code = ErrorCode::kBusy;
      r.message = "command queue is full; not executed, retry later";
      break;
    case SubmitResult::Kind::kInvalid:
      r.code = ErrorCode::kRejected;
      r.message = sr.reason;
      break;
  }
  return r;
}

void RequestHandler::handle(std::string_view identity, ByteView request, Bytes& reply_out) {
  requests_.fetch_add(1, kRelaxed);
  try {
    auto decoded = decode_request(request);
    if (!decoded) {
      Reply r;
      r.id = decoded.error.id;
      r.code = decoded.error.code;
      r.message = std::move(decoded.error.message);
      finish(r, reply_out);
      return;
    }
    const Request& req = *decoded.value;
    const CommandType type = command_type(req.command);
    const bool cacheable = !is_read_only(type);
    const auto now = clock_();
    const std::uint64_t hash = cacheable ? fnv1a64(request) : 0;

    if (cacheable) {
      if (const auto* hit = cache_.find(identity, req.id, now)) {
        if (hit->request_hash == hash) {
          cache_hits_.fetch_add(1, kRelaxed);
          reply_out = hit->reply;  // the original reply, byte for byte; not executed again
          replies_by_code_[static_cast<std::size_t>(hit->code)].fetch_add(1, kRelaxed);
          return;
        }
        Reply r;
        r.id = req.id;
        r.code = ErrorCode::kIdReused;
        r.message = "request id " + std::to_string(req.id) +
                    " was already used by this client for a different request";
        finish(r, reply_out);
        return;
      }
    }

    if (auto err = validate(req.command, config_.limits)) {
      Reply r;
      r.id = req.id;
      r.code = ErrorCode::kInvalidArgument;
      r.message = std::move(*err);
      finish(r, reply_out);
      return;
    }

    const Reply r = dispatch(req);
    finish(r, reply_out);
    // Cache definitive outcomes only. BUSY means "not executed": a retry must run again.
    if (cacheable && (r.code == ErrorCode::kOk || r.code == ErrorCode::kRejected)) {
      cache_.insert(identity, req.id, hash, r.code, reply_out, now);
    }
  } catch (const std::exception& e) {
    make_error_reply(ErrorCode::kInternal, std::string("internal error: ") + e.what(), reply_out);
  } catch (...) {
    make_error_reply(ErrorCode::kInternal, "internal error", reply_out);
  }
}

HandlerStats RequestHandler::stats() const noexcept {
  HandlerStats s;
  s.requests = requests_.load(kRelaxed);
  for (std::size_t i = 0; i < kNumErrorCodes; ++i)
    s.replies_by_code[i] = replies_by_code_[i].load(kRelaxed);
  s.cache_hits = cache_hits_.load(kRelaxed);
  s.sink_calls = sink_calls_.load(kRelaxed);
  s.state_reads = state_reads_.load(kRelaxed);
  return s;
}

}  // namespace rcs::api
