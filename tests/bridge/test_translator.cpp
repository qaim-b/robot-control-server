// Translator rules with a fake sink and a hand-driven clock: no sockets, no threads.
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <variant>
#include <vector>

#include "rcs/api/codec.hpp"
#include "rcs/bridge/json.hpp"
#include "rcs/bridge/translator.hpp"
#include "rcs/obs/metrics.hpp"

namespace {

using namespace rcs;
using namespace rcs::bridge;
using namespace std::chrono_literals;
using api::RobotMode;

struct Sent {
  std::optional<ViewerId> to;  // nullopt: broadcast
  std::string text;
  MessageClass cls;
  json::Value v;
  std::string type() const { return v.find("type") ? v.find("type")->string : ""; }
};

struct Request {
  Channel channel;
  api::Bytes bytes;
  api::Request req;
};

class FakeSink final : public TranslatorSink {
 public:
  std::vector<Sent> out;
  std::vector<Request> requests;
  bool accept_requests = true;

  void send(ViewerId viewer, std::string_view text, MessageClass cls) override {
    record(viewer, text, cls);
  }
  void broadcast(std::string_view text, MessageClass cls) override {
    record(std::nullopt, text, cls);
  }
  bool send_request(Channel channel, api::ByteView bytes) override {
    if (!accept_requests) return false;
    auto d = api::decode_request(bytes);
    EXPECT_TRUE(d.value) << "the bridge sent a request the server cannot decode";
    requests.push_back(
        {channel, api::Bytes(bytes.begin(), bytes.end()), d.value.value_or(api::Request{})});
    return true;
  }

  // Messages of one type (to a viewer or broadcast), oldest first.
  std::vector<const Sent*> of(std::string_view type) const {
    std::vector<const Sent*> r;
    for (const Sent& s : out) {
      if (s.type() == type) r.push_back(&s);
    }
    return r;
  }
  void clear() {
    out.clear();
    requests.clear();
  }

 private:
  void record(std::optional<ViewerId> to, std::string_view text, MessageClass cls) {
    auto v = json::parse(text);
    ASSERT_TRUE(v) << "not JSON: " << text;
    out.push_back({to, std::string(text), cls, std::move(*v)});
  }
};

class TranslatorTest : public ::testing::Test {
 protected:
  TranslatorTest() : metrics_(registry_) {
    TranslatorConfig cfg;
    cfg.hello.server = "test";
    cfg.hello.items = {"box_00", "box_01", "box_11"};
    cfg.api_endpoint = "tcp://test:5555";
    tr_ = std::make_unique<Translator>(cfg, sink_, metrics_);
  }

  api::RobotStateSnapshot snap(RobotMode mode, std::uint64_t job = 0) {
    api::RobotStateSnapshot s;
    s.sequence = ++seq_;
    ts_ += 4'000'000;  // 250 Hz
    s.timestamp_ns = ts_;
    s.mode = mode;
    s.job_id = job;
    s.q = {0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0};
    if (mode == RobotMode::kMoving) s.qd = {0.1, 0.0, 0.0, 0.0, 0.0, 0.0};
    return s;
  }
  void state(RobotMode mode, std::uint64_t job = 0) { tr_->on_state(snap(mode, job), now_); }

  void command(ViewerId viewer, const std::string& text) {
    Incoming in{viewer, text, false, now_};
    tr_->on_viewer_messages(std::span<const Incoming>(&in, 1), now_);
  }
  std::string cmd(std::string_view id, std::string_view name, std::string_view args = "") {
    std::string s =
        R"({"type":"command","id":")" + std::string(id) + R"(","cmd":")" + std::string(name) + "\"";
    if (!args.empty()) s += R"(,"args":)" + std::string(args);
    return s + "}";
  }

  void reply(const Request& r, api::ErrorCode code, api::ReplyResult result = {},
             std::string message = "") {
    api::Reply rep;
    rep.id = r.req.id;
    rep.code = code;
    rep.message = std::move(message);
    rep.result = result;
    const api::Bytes b = api::encode_reply(rep);
    tr_->on_reply(r.channel, b, now_);
  }

  void advance(Clock::duration d) { now_ += d; }

  obs::MetricsRegistry registry_;
  BridgeMetrics metrics_;
  FakeSink sink_;
  std::unique_ptr<Translator> tr_;
  Clock::time_point now_ = Clock::time_point{} + 1000s;
  std::uint64_t seq_ = 100;
  std::uint64_t ts_ = 5'000'000'000;
};

TEST_F(TranslatorTest, NewViewerGetsHelloThenStatus) {
  tr_->viewer_opened(7, now_);
  ASSERT_EQ(sink_.out.size(), 2U);
  EXPECT_EQ(sink_.out[0].type(), "hello");
  EXPECT_EQ(sink_.out[0].to, 7U);
  EXPECT_EQ(sink_.out[1].type(), "status");
  EXPECT_EQ(sink_.out[1].v.find("state")->string, "offline");  // no state yet
  EXPECT_EQ(sink_.out[1].cls, MessageClass::kReliable);
  sink_.clear();
  state(RobotMode::kIdle);
  tr_->viewer_opened(8, now_);
  EXPECT_EQ(sink_.of("status").back()->v.find("state")->string, "idle");
}

TEST_F(TranslatorTest, StreamsNewSamplesAtTheStreamRateWithIncreasingSeqAndT) {
  state(RobotMode::kIdle);
  // The first state changes the status (offline -> idle).
  ASSERT_EQ(sink_.of("status").size(), 1U);
  EXPECT_EQ(sink_.of("status")[0]->cls, MessageClass::kReliable);
  sink_.clear();
  std::uint64_t last_seq = 0;
  double last_t = -1.0;
  int frames = 0;
  // 1 s of 250 Hz states, ticking every millisecond.
  for (int ms = 0; ms < 1000; ++ms) {
    if (ms % 4 == 0) state(RobotMode::kIdle);
    tr_->on_tick(now_);
    advance(1ms);
  }
  for (const Sent* s : sink_.of("state")) {
    ++frames;
    EXPECT_EQ(s->cls, MessageClass::kStream);
    EXPECT_FALSE(s->to);
    const auto seq = static_cast<std::uint64_t>(s->v.find("seq")->number);
    const double t = s->v.find("t")->number;
    EXPECT_GT(seq, last_seq);
    EXPECT_GT(t, last_t);
    last_seq = seq;
    last_t = t;
    EXPECT_EQ(s->v.find("poses")->items.size(), 49U);
  }
  EXPECT_GE(frames, 59);
  EXPECT_LE(frames, 61);
  // Periodic status at 5 Hz, as stream messages.
  const auto statuses = sink_.of("status");
  EXPECT_GE(statuses.size(), 4U);
  EXPECT_LE(statuses.size(), 6U);
  for (const Sent* s : statuses) EXPECT_EQ(s->cls, MessageClass::kStream);
  // The newest sample goes out at the next stream tick; after that, no new sample, no frame.
  const std::size_t before = sink_.of("state").size();
  advance(20ms);
  tr_->on_tick(now_);
  EXPECT_EQ(sink_.of("state").size(), before + 1);
  sink_.clear();
  advance(100ms);
  tr_->on_tick(now_);
  EXPECT_TRUE(sink_.of("state").empty());
}

TEST_F(TranslatorTest, TimelineStartsAtTheFirstSampleAndRestartsWithTheController) {
  state(RobotMode::kIdle);
  tr_->on_tick(now_);
  EXPECT_DOUBLE_EQ(sink_.of("state").back()->v.find("t")->number, 0.0);
  for (int i = 0; i < 250; ++i) state(RobotMode::kIdle);
  advance(1s);
  tr_->on_tick(now_);
  EXPECT_NEAR(sink_.of("state").back()->v.find("t")->number, 1.0, 1e-6);
  // The controller restarts: sequence and clock start again.
  seq_ = 0;
  ts_ = 1'000'000'000;
  state(RobotMode::kIdle);
  advance(20ms);
  tr_->on_tick(now_);
  EXPECT_DOUBLE_EQ(sink_.of("state").back()->v.find("t")->number, 0.0);
  EXPECT_EQ(sink_.of("state").back()->v.find("seq")->number, 1.0);
}

TEST_F(TranslatorTest, SendJobFlow) {
  state(RobotMode::kIdle);
  sink_.clear();
  command(1, cmd("c1", "send_job", R"({"item":"box_11"})"));
  ASSERT_EQ(sink_.requests.size(), 1U);
  EXPECT_EQ(sink_.requests[0].channel, Channel::kCommands);
  const auto* pp = std::get_if<api::PickPlace>(&sink_.requests[0].req.command);
  ASSERT_NE(pp, nullptr);
  EXPECT_EQ(pp->box_id, 2U);       // index in hello.items
  EXPECT_TRUE(sink_.out.empty());  // nothing until the controller answers
  EXPECT_EQ(tr_->inflight(), 1U);

  // A second job while the first waits for its reply: busy, without asking the controller.
  command(2, cmd("c2", "send_job", R"({"item":"box_00"})"));
  ASSERT_EQ(sink_.of("error").size(), 1U);
  EXPECT_EQ(sink_.of("error")[0]->v.find("code")->string, "busy");
  EXPECT_EQ(sink_.of("error")[0]->to, 2U);
  EXPECT_EQ(sink_.requests.size(), 1U);

  advance(3ms);
  reply(sink_.requests[0], api::ErrorCode::kOk, api::JobAccepted{7});
  const auto acks = sink_.of("ack");
  ASSERT_EQ(acks.size(), 1U);
  EXPECT_EQ(acks[0]->to, 1U);
  EXPECT_EQ(acks[0]->v.find("id")->string, "c1");
  EXPECT_EQ(acks[0]->v.find("cmd")->string, "send_job");
  EXPECT_EQ(acks[0]->v.find("job")->string, "J7");
  EXPECT_EQ(tr_->inflight(), 0U);
  EXPECT_EQ(metrics_.command_latency[0]->data().count(), 1U);

  // Accepted but not yet in the stream (state still idle): still busy.
  sink_.clear();
  state(RobotMode::kIdle);
  command(2, cmd("c3", "send_job", R"({"item":"box_00"})"));
  EXPECT_EQ(sink_.of("error").at(0)->v.find("code")->string, "busy");

  // The job shows up: status names it, with the item this bridge sent.
  sink_.clear();
  state(RobotMode::kMoving, 7);
  const auto st = sink_.of("status");
  ASSERT_EQ(st.size(), 1U);
  EXPECT_EQ(st[0]->v.find("state")->string, "moving");
  EXPECT_EQ(st[0]->v.find("job")->find("id")->string, "J7");
  EXPECT_EQ(st[0]->v.find("job")->find("item")->string, "box_11");
  EXPECT_EQ(st[0]->v.find("job")->find("phase")->string, "Moving");
  command(2, cmd("c4", "send_job", R"({"item":"box_00"})"));
  EXPECT_EQ(sink_.of("error").at(0)->v.find("code")->string, "busy");

  // Done: idle again, a new job goes through.
  sink_.clear();
  state(RobotMode::kIdle);
  EXPECT_TRUE(sink_.of("status").at(0)->v.find("job")->is_null());
  command(2, cmd("c5", "send_job", R"({"item":"box_00"})"));
  EXPECT_EQ(sink_.requests.size(), 1U);
}

TEST_F(TranslatorTest, AcceptedJobThatNeverShowsUpStopsBlockingAfterTheSettleTime) {
  state(RobotMode::kIdle);
  command(1, cmd("c1", "send_job", R"({"item":"box_00"})"));
  reply(sink_.requests.at(0), api::ErrorCode::kOk, api::JobAccepted{3});
  sink_.clear();
  advance(300ms);
  state(RobotMode::kIdle);
  tr_->on_tick(now_);
  command(1, cmd("c2", "send_job", R"({"item":"box_00"})"));
  EXPECT_EQ(sink_.requests.size(), 1U);
  EXPECT_TRUE(sink_.of("error").empty());
}

TEST_F(TranslatorTest, OtherClientsJobsAreLabelled) {
  state(RobotMode::kMoving, 42);
  EXPECT_EQ(sink_.of("status").back()->v.find("job")->find("item")->string, "another client's job");
  EXPECT_EQ(sink_.of("status").back()->v.find("job")->find("id")->string, "J42");
}

TEST_F(TranslatorTest, ArgumentAndShapeErrors) {
  state(RobotMode::kIdle);
  sink_.clear();
  command(1, cmd("c1", "send_job", R"({"item":"box_99"})"));
  command(1, "{nope");
  command(1, cmd("c3", "dance"));
  Incoming bin{1, "\x01\x02", true, now_};
  tr_->on_viewer_messages(std::span<const Incoming>(&bin, 1), now_);
  const auto errs = sink_.of("error");
  ASSERT_EQ(errs.size(), 4U);
  EXPECT_EQ(errs[0]->v.find("code")->string, "invalid_argument");
  EXPECT_EQ(errs[0]->v.find("id")->string, "c1");
  EXPECT_EQ(errs[0]->v.find("cmd")->string, "send_job");
  EXPECT_EQ(errs[1]->v.find("code")->string, "malformed");
  EXPECT_TRUE(errs[1]->v.find("id")->is_null());
  EXPECT_EQ(errs[2]->v.find("code")->string, "unknown_command");
  EXPECT_EQ(errs[2]->v.find("id")->string, "c3");
  EXPECT_EQ(errs[3]->v.find("code")->string, "malformed");
  EXPECT_TRUE(sink_.requests.empty());
}

TEST_F(TranslatorTest, EStopUsesItsOwnChannelCoalescesAndEmitsOneEvent) {
  state(RobotMode::kMoving, 5);
  advance(10ms);  // the event time is the newest sample's time plus the time since it arrived
  sink_.clear();
  command(1, cmd("e1", "estop"));
  command(2, cmd("e2", "estop"));
  ASSERT_EQ(sink_.requests.size(), 1U);
  EXPECT_EQ(sink_.requests[0].channel, Channel::kEStop);
  EXPECT_TRUE(std::holds_alternative<api::EStop>(sink_.requests[0].req.command));
  reply(sink_.requests[0], api::ErrorCode::kOk);
  const auto acks = sink_.of("ack");
  ASSERT_EQ(acks.size(), 2U);
  EXPECT_EQ(acks[0]->v.find("id")->string, "e1");
  EXPECT_EQ(acks[1]->v.find("id")->string, "e2");
  EXPECT_EQ(acks[1]->to, 2U);
  const auto events = sink_.of("event");
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events[0]->v.find("kind")->string, "stop");
  EXPECT_EQ(events[0]->v.find("label")->string, "Emergency stop");
  EXPECT_NEAR(events[0]->v.find("t")->number, 0.010, 1e-6);
  EXPECT_FALSE(events[0]->to);

  // The controller's ESTOP that follows is ours: no second event.
  sink_.clear();
  state(RobotMode::kEStop);
  EXPECT_TRUE(sink_.of("event").empty());
  EXPECT_EQ(sink_.of("status").at(0)->v.find("state")->string, "estop");

  // EStop while already in ESTOP: ack, no event.
  sink_.clear();
  command(1, cmd("e3", "estop"));
  reply(sink_.requests.at(0), api::ErrorCode::kOk);
  EXPECT_EQ(sink_.of("ack").size(), 1U);
  EXPECT_TRUE(sink_.of("event").empty());
}

TEST_F(TranslatorTest, EStopGoesFirstInABatchAndIsNeverGated) {
  // Even with no state at all (stale), and even behind other commands in the same batch.
  std::vector<Incoming> batch{{1, cmd("c1", "send_job", R"({"item":"box_00"})"), false, now_},
                              {1, cmd("c2", "stop"), false, now_},
                              {2, cmd("e1", "estop"), false, now_}};
  tr_->on_viewer_messages(batch, now_);
  ASSERT_EQ(sink_.requests.size(), 1U);
  EXPECT_EQ(sink_.requests[0].channel, Channel::kEStop);
  // The other two were refused (no controller state), after the estop went out.
  EXPECT_EQ(sink_.of("error").size(), 2U);
  EXPECT_EQ(sink_.of("error")[0]->v.find("code")->string, "unavailable");
}

TEST_F(TranslatorTest, ExternalEStopAndFaultProduceEvents) {
  state(RobotMode::kMoving, 1);
  sink_.clear();
  state(RobotMode::kEStop);
  ASSERT_EQ(sink_.of("event").size(), 1U);
  EXPECT_EQ(sink_.of("event")[0]->v.find("label")->string,
            "Emergency stop (not sent from a viewer)");
  sink_.clear();
  auto s = snap(RobotMode::kFault);
  s.fault_code = 3;
  tr_->on_state(s, now_);
  ASSERT_EQ(sink_.of("event").size(), 1U);
  EXPECT_EQ(sink_.of("event")[0]->v.find("kind")->string, "fault");
  EXPECT_EQ(sink_.of("status").at(0)->v.find("fault")->string, "fault code 3");
}

TEST_F(TranslatorTest, ResetRules) {
  state(RobotMode::kIdle);
  sink_.clear();
  command(1, cmd("r1", "reset"));  // idle: no-op ack, controller not involved
  EXPECT_EQ(sink_.of("ack").size(), 1U);
  EXPECT_TRUE(sink_.requests.empty());

  sink_.clear();
  auto s = snap(RobotMode::kEStop);
  s.qd[3] = 0.2;  // still braking
  tr_->on_state(s, now_);
  command(1, cmd("r2", "reset"));
  ASSERT_EQ(sink_.of("error").size(), 1U);
  EXPECT_EQ(sink_.of("error")[0]->v.find("code")->string, "rejected");
  EXPECT_TRUE(sink_.requests.empty());

  state(RobotMode::kEStop);  // qd = 0
  command(1, cmd("r3", "reset"));
  ASSERT_EQ(sink_.requests.size(), 1U);
  EXPECT_TRUE(std::holds_alternative<api::Reset>(sink_.requests[0].req.command));
  reply(sink_.requests[0], api::ErrorCode::kOk);
  EXPECT_EQ(sink_.of("ack").size(), 1U);

  sink_.clear();
  state(RobotMode::kMoving, 9);
  command(1, cmd("r4", "reset"));
  EXPECT_EQ(sink_.of("error").at(0)->v.find("code")->string, "rejected");
}

TEST_F(TranslatorTest, StopRulesAndEvent) {
  state(RobotMode::kIdle);
  sink_.clear();
  command(1, cmd("s1", "stop"));
  EXPECT_EQ(sink_.of("error").at(0)->v.find("code")->string, "rejected");
  EXPECT_TRUE(sink_.requests.empty());

  state(RobotMode::kMoving, 4);
  sink_.clear();
  command(1, cmd("s2", "stop"));
  ASSERT_EQ(sink_.requests.size(), 1U);
  EXPECT_EQ(sink_.requests[0].channel, Channel::kCommands);
  EXPECT_TRUE(std::holds_alternative<api::Stop>(sink_.requests[0].req.command));
  reply(sink_.requests[0], api::ErrorCode::kOk);
  EXPECT_EQ(sink_.of("event").at(0)->v.find("label")->string, "Stop");
  EXPECT_EQ(sink_.of("ack").size(), 1U);
}

TEST_F(TranslatorTest, ControllerErrorsMapToViewerCodes) {
  state(RobotMode::kIdle);
  command(1, cmd("c1", "send_job", R"({"item":"box_00"})"));
  reply(sink_.requests.at(0), api::ErrorCode::kRejected, {}, "robot is in ESTOP; send Reset first");
  command(1, cmd("c2", "send_job", R"({"item":"box_00"})"));
  reply(sink_.requests.at(1), api::ErrorCode::kBusy);
  command(1, cmd("c3", "send_job", R"({"item":"box_00"})"));
  reply(sink_.requests.at(2), api::ErrorCode::kMalformed, {}, "bad");
  const auto errs = sink_.of("error");
  ASSERT_EQ(errs.size(), 3U);
  EXPECT_EQ(errs[0]->v.find("code")->string, "rejected");
  EXPECT_EQ(errs[0]->v.find("message")->string, "robot is in ESTOP; send Reset first");
  EXPECT_EQ(errs[1]->v.find("code")->string, "busy");
  EXPECT_EQ(errs[2]->v.find("code")->string, "internal");
  EXPECT_EQ(errs[2]->v.find("message")->string, "controller replied MALFORMED: bad");
  EXPECT_EQ(metrics_.commands_error[0]->value(), 3U);
}

TEST_F(TranslatorTest, RetriesWithTheSameBytesThenGivesUp) {
  state(RobotMode::kMoving, 1);
  sink_.clear();
  command(1, cmd("s1", "stop"));
  ASSERT_EQ(sink_.requests.size(), 1U);
  for (int i = 0; i < 2; ++i) {
    advance(401ms);
    state(RobotMode::kMoving, 1);  // keep the controller fresh
    tr_->on_tick(now_);
  }
  ASSERT_EQ(sink_.requests.size(), 3U);
  EXPECT_EQ(sink_.requests[1].bytes, sink_.requests[0].bytes);
  EXPECT_EQ(sink_.requests[2].bytes, sink_.requests[0].bytes);
  EXPECT_TRUE(sink_.of("error").empty());
  advance(401ms);
  tr_->on_tick(now_);
  ASSERT_EQ(sink_.of("error").size(), 1U);
  EXPECT_EQ(sink_.of("error")[0]->v.find("code")->string, "unavailable");
  EXPECT_EQ(tr_->inflight(), 0U);
  EXPECT_EQ(metrics_.api_retries.value(), 2U);
  EXPECT_EQ(metrics_.api_timeouts.value(), 1U);
  // The reply that finally comes is dropped.
  reply(sink_.requests[0], api::ErrorCode::kOk);
  EXPECT_TRUE(sink_.of("ack").empty());
  EXPECT_EQ(metrics_.api_stale_replies.value(), 1U);
}

TEST_F(TranslatorTest, ReplyOnTheWrongChannelOrUndecodableIsIgnored) {
  state(RobotMode::kMoving, 1);
  command(1, cmd("s1", "stop"));
  api::Reply rep;
  rep.id = sink_.requests.at(0).req.id;
  const api::Bytes b = api::encode_reply(rep);
  tr_->on_reply(Channel::kEStop, b, now_);
  const api::Bytes junk{0xc1, 0x00};
  tr_->on_reply(Channel::kCommands, junk, now_);
  EXPECT_EQ(tr_->inflight(), 1U);
  EXPECT_EQ(metrics_.api_stale_replies.value(), 2U);
}

TEST_F(TranslatorTest, NoControllerMeansUnavailable) {
  sink_.accept_requests = false;
  state(RobotMode::kIdle);
  sink_.clear();
  command(1, cmd("e1", "estop"));
  ASSERT_EQ(sink_.of("error").size(), 1U);
  EXPECT_EQ(sink_.of("error")[0]->v.find("code")->string, "unavailable");
  EXPECT_EQ(metrics_.api_send_failures.value(), 1U);
  EXPECT_EQ(tr_->inflight(), 0U);
}

TEST_F(TranslatorTest, StaleControllerGoesOfflineAndBack) {
  state(RobotMode::kIdle);
  sink_.clear();
  advance(1001ms);
  tr_->on_tick(now_);
  const auto st = sink_.of("status");
  ASSERT_FALSE(st.empty());
  EXPECT_EQ(st[0]->v.find("state")->string, "offline");
  EXPECT_EQ(st[0]->cls, MessageClass::kReliable);
  EXPECT_NE(st[0]->v.find("fault")->string.find("tcp://test:5555"), std::string::npos);
  command(1, cmd("c1", "send_job", R"({"item":"box_00"})"));
  EXPECT_EQ(sink_.of("error").at(0)->v.find("code")->string, "unavailable");
  EXPECT_TRUE(sink_.requests.empty());
  sink_.clear();
  state(RobotMode::kIdle);
  EXPECT_EQ(sink_.of("status").at(0)->v.find("state")->string, "idle");
}

TEST_F(TranslatorTest, ClosedViewerGetsNothingButOthersStillDo) {
  state(RobotMode::kMoving, 1);
  command(1, cmd("e1", "estop"));
  command(2, cmd("e2", "estop"));
  tr_->viewer_closed(1);
  ASSERT_EQ(sink_.requests.size(), 1U);
  const Request r = sink_.requests[0];
  sink_.clear();
  reply(r, api::ErrorCode::kOk);
  const auto acks = sink_.of("ack");
  ASSERT_EQ(acks.size(), 1U);
  EXPECT_EQ(acks[0]->to, 2U);
}

TEST_F(TranslatorTest, QuaternionSignsStayContinuous) {
  state(RobotMode::kIdle);
  // Spin every joint through more than a full turn in small steps.
  for (int k = 0; k < 200; ++k) {
    auto s = snap(RobotMode::kMoving, 1);
    for (std::size_t j = 0; j < 6; ++j) s.q[j] = 0.05 * k * static_cast<double>(j + 1);
    tr_->on_state(s, now_);
    advance(17ms);
    tr_->on_tick(now_);
  }
  const auto frames = sink_.of("state");
  ASSERT_GT(frames.size(), 150U);
  int checked = 0;
  for (std::size_t f = 1; f < frames.size(); ++f) {
    const auto& a = frames[f - 1]->v.find("poses")->items;
    const auto& b = frames[f]->v.find("poses")->items;
    for (std::size_t body = 0; body < 7; ++body) {
      double dot = 0.0;
      for (std::size_t c = 3; c < 7; ++c) dot += a[7 * body + c].number * b[7 * body + c].number;
      EXPECT_GT(dot, 0.0) << "frame " << f << " body " << body;
      ++checked;
    }
  }
  EXPECT_GT(checked, 1000);
}

// ---- M5: item poses and the heartbeat ---------------------------------------------------------

class KitchenTranslatorTest : public TranslatorTest {
 protected:
  KitchenTranslatorTest() {
    TranslatorConfig cfg;
    cfg.hello.server = "test";
    cfg.hello.items = {"milk_carton_00", "rice_bag_01"};
    cfg.hello.item_bodies = cfg.hello.items;
    cfg.heartbeat = 100ms;
    cfg.api_endpoint = "tcp://test:5555";
    tr_ = std::make_unique<Translator>(cfg, sink_, metrics_);
  }
  api::RobotStateSnapshot with_items(RobotMode mode, double qw = 1.0) {
    auto s = snap(mode);
    s.num_items = 2;
    s.held_item = 1;
    s.items[0] = {0.4, 0.3, 0.05, qw, 0.0, 0.0, std::sqrt(1.0 - qw * qw)};
    s.items[1] = {-0.6, 0.2, 0.22, 1.0, 0.0, 0.0, 0.0};
    return s;
  }
};

TEST_F(KitchenTranslatorTest, ItemBodiesFollowTheArmInHelloAndInEveryState) {
  tr_->viewer_opened(1, now_);
  const auto hello = sink_.of("hello");
  ASSERT_EQ(hello.size(), 1U);
  const auto& bodies = hello[0]->v.find("bodies")->items;
  ASSERT_EQ(bodies.size(), 9U);
  EXPECT_EQ(bodies[6].string, "suction_tool") << "the arm's bodies first";
  EXPECT_EQ(bodies[7].string, "milk_carton_00");
  EXPECT_EQ(bodies[8].string, "rice_bag_01");

  tr_->on_state(with_items(RobotMode::kIdle), now_);
  tr_->on_tick(now_);
  const auto frames = sink_.of("state");
  ASSERT_EQ(frames.size(), 1U);
  const auto& poses = frames[0]->v.find("poses")->items;
  ASSERT_EQ(poses.size(), 63U) << "7 numbers for each of the 9 bodies";
  EXPECT_DOUBLE_EQ(poses[49].number, 0.4);
  EXPECT_DOUBLE_EQ(poses[51].number, 0.05);
  EXPECT_DOUBLE_EQ(poses[56].number, -0.6);
  EXPECT_DOUBLE_EQ(poses[59].number, 1.0);
}

TEST_F(KitchenTranslatorTest, AStateWithoutTheItemsIsNotStreamedButCounted) {
  tr_->viewer_opened(1, now_);
  state(RobotMode::kIdle);  // no scene: num_items = 0
  tr_->on_tick(now_);
  advance(20ms);
  tr_->on_tick(now_);  // the same sample again: counted once
  EXPECT_TRUE(sink_.of("state").empty());
  EXPECT_EQ(metrics_.states_without_items.value(), 1U);
  EXPECT_EQ(sink_.of("status").back()->v.find("state")->string, "idle") << "status still works";
  tr_->on_state(with_items(RobotMode::kIdle), now_);
  advance(20ms);
  tr_->on_tick(now_);
  EXPECT_EQ(sink_.of("state").size(), 1U);
}

TEST_F(KitchenTranslatorTest, ItemQuaternionSignsStayContinuous) {
  tr_->viewer_opened(1, now_);
  tr_->on_state(with_items(RobotMode::kIdle, 0.8), now_);
  tr_->on_tick(now_);
  auto flipped = with_items(RobotMode::kIdle, 0.8);
  for (std::size_t c = 3; c < 7; ++c) flipped.items[0][c] = -flipped.items[0][c];
  tr_->on_state(flipped, now_);
  advance(20ms);
  tr_->on_tick(now_);
  const auto frames = sink_.of("state");
  ASSERT_EQ(frames.size(), 2U);
  const auto& b = frames[1]->v.find("poses")->items;
  EXPECT_NEAR(b[52].number, 0.8, 1e-6) << "same rotation, the previous frame's sign";
  EXPECT_NEAR(b[55].number, 0.6, 1e-6);
}

TEST_F(KitchenTranslatorTest, PingsTheControllerOnlyWhileAViewerIsConnected) {
  state(RobotMode::kIdle);
  for (int ms = 0; ms < 500; ms += 10) {
    tr_->on_tick(now_);
    advance(10ms);
  }
  EXPECT_TRUE(sink_.requests.empty()) << "no viewer, no heartbeat";

  tr_->viewer_opened(1, now_);
  for (int ms = 0; ms < 1000; ms += 10) {
    tr_->on_tick(now_);
    advance(10ms);
  }
  ASSERT_GE(sink_.requests.size(), 9U);
  ASSERT_LE(sink_.requests.size(), 11U);
  std::uint64_t last_id = 0;
  for (const Request& r : sink_.requests) {
    EXPECT_TRUE(std::holds_alternative<api::Ping>(r.req.command));
    EXPECT_EQ(r.channel, Channel::kCommands);
    EXPECT_GE(r.req.id, kHeartbeatIdBase);
    EXPECT_GT(r.req.id, last_id);
    last_id = r.req.id;
  }
  EXPECT_EQ(metrics_.heartbeats_sent.value(), sink_.requests.size());
  EXPECT_LE(tr_->next_deadline(), now_ + 100ms);

  // Their replies are expected, not stale.
  reply(sink_.requests.front(), api::ErrorCode::kOk);
  EXPECT_EQ(metrics_.heartbeat_replies.value(), 1U);
  EXPECT_EQ(metrics_.api_stale_replies.value(), 0U);
  EXPECT_EQ(tr_->inflight(), 0U) << "pings never wait for a reply";

  // A viewer command still works alongside.
  tr_->on_state(with_items(RobotMode::kIdle), now_);
  command(1, cmd("c1", "send_job", R"({"item":"rice_bag_01"})"));
  const auto& job = sink_.requests.back();
  ASSERT_TRUE(std::holds_alternative<api::PickPlace>(job.req.command));
  EXPECT_EQ(std::get<api::PickPlace>(job.req.command).box_id, 1U);
  EXPECT_LT(job.req.id, kHeartbeatIdBase);

  tr_->viewer_closed(1);
  sink_.clear();
  for (int ms = 0; ms < 500; ms += 10) {
    tr_->on_tick(now_);
    advance(10ms);
  }
  for (const Request& r : sink_.requests) {
    EXPECT_FALSE(std::holds_alternative<api::Ping>(r.req.command)) << "the last viewer left";
  }
}

}  // namespace
