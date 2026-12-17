// Request logic without sockets: dispatch, idempotency, backpressure, error replies.
#include <gtest/gtest.h>

#include <limits>

#include "fakes.hpp"
#include "rcs/api/request_handler.hpp"

namespace rcs::api {
namespace {

using test::encode;
using test::FakeSink;
using test::FakeState;

class Handler : public ::testing::Test {
 protected:
  Reply send(std::string_view who, const Bytes& req) {
    Bytes out;
    handler.handle(who, req, out);
    last_bytes = out;
    auto d = decode_reply(out);
    EXPECT_TRUE(d) << d.error.message;
    return d ? *d.value : Reply{};
  }

  FakeSink sink;
  FakeState state;
  RequestHandler handler{
      {ValidationLimits{}, IdempotencyCache::Config{64, std::chrono::seconds{60}}}, sink, state};
  Bytes last_bytes;
};

TEST_F(Handler, MotionCommandIsSubmittedAndJobIdReturned) {
  const Reply r = send("c1", encode(1, test::valid_movej()));
  EXPECT_EQ(r.code, ErrorCode::kOk) << r.message;
  EXPECT_EQ(r.id, 1U);
  ASSERT_TRUE(std::holds_alternative<JobAccepted>(r.result));
  EXPECT_EQ(std::get<JobAccepted>(r.result).job_id, 100U);
  ASSERT_EQ(sink.received().size(), 1U);
  EXPECT_EQ(std::get<MoveJ>(sink.received()[0]), test::valid_movej());
}

TEST_F(Handler, EachCommandReachesItsBackendMethod) {
  EXPECT_EQ(send("c", encode(1, PickPlace{3})).code, ErrorCode::kOk);
  EXPECT_EQ(send("c", encode(2, RunJob{{0, 1}})).code, ErrorCode::kOk);
  EXPECT_EQ(send("c", encode(3, Stop{})).code, ErrorCode::kOk);
  EXPECT_EQ(send("c", encode(4, EStop{})).code, ErrorCode::kOk);
  EXPECT_EQ(send("c", encode(5, Reset{})).code, ErrorCode::kOk);
  EXPECT_EQ(send("c", encode(6, SetPayload{2.5, Eigen::Vector3d(0, 0, 0.05)})).code,
            ErrorCode::kOk);
  EXPECT_EQ(sink.submits, 2);
  EXPECT_EQ(sink.stops, 1);
  EXPECT_EQ(sink.estops, 1);
  EXPECT_EQ(sink.resets, 1);
  EXPECT_EQ(sink.payloads, 1);
  EXPECT_EQ(sink.last_payload().mass, 2.5);

  const Reply st = send("c", encode(7, GetState{}));
  ASSERT_TRUE(std::holds_alternative<RobotStateSnapshot>(st.result));
  EXPECT_EQ(std::get<RobotStateSnapshot>(st.result).job_id, 7U);
  const Reply pong = send("c", encode(8, Ping{}));
  ASSERT_TRUE(std::holds_alternative<Pong>(pong.result));
  EXPECT_GT(std::get<Pong>(pong.result).server_time_ns, 0U);
  EXPECT_EQ(sink.heartbeats, 1) << "a Ping is a heartbeat";
  send("c", encode(9, GetState{}));
  EXPECT_EQ(sink.heartbeats, 1) << "GetState is not";
}

TEST_F(Handler, RetryWithSameIdIsNotExecutedTwiceAndGetsTheSameBytes) {
  const Bytes req = encode(42, test::valid_movej());
  const Reply first = send("client-A", req);
  const Bytes first_bytes = last_bytes;
  const Reply retry = send("client-A", req);
  EXPECT_EQ(sink.submits, 1);
  EXPECT_EQ(last_bytes, first_bytes);
  EXPECT_EQ(retry, first);
  EXPECT_EQ(handler.stats().cache_hits, 1U);
  EXPECT_EQ(handler.stats().replies(ErrorCode::kOk), 2U);
}

TEST_F(Handler, SameIdFromAnotherClientIsADifferentRequest) {
  const Bytes req = encode(42, test::valid_movej());
  send("client-A", req);
  const Reply other = send("client-B", req);
  EXPECT_EQ(other.code, ErrorCode::kOk);
  EXPECT_EQ(sink.submits, 2);
  EXPECT_EQ(std::get<JobAccepted>(other.result).job_id, 101U);
}

TEST_F(Handler, ReusingAnIdForADifferentRequestIsRefused) {
  send("c", encode(5, test::valid_movej(0.0)));
  const Reply r = send("c", encode(5, test::valid_movej(0.3)));
  EXPECT_EQ(r.code, ErrorCode::kIdReused);
  EXPECT_EQ(r.id, 5U);
  EXPECT_EQ(sink.submits, 1);
}

TEST_F(Handler, BusyIsNotCachedSoARetryRunsAgain) {
  sink.busy = true;
  const Bytes req = encode(9, test::valid_movej());
  const Reply busy = send("c", req);
  EXPECT_EQ(busy.code, ErrorCode::kBusy);
  EXPECT_EQ(sink.submits, 1);
  sink.busy = false;
  const Reply ok = send("c", req);
  EXPECT_EQ(ok.code, ErrorCode::kOk);
  EXPECT_EQ(sink.submits, 2);
  const Reply cached = send("c", req);  // now it is cached
  EXPECT_EQ(cached, ok);
  EXPECT_EQ(sink.submits, 2);
}

TEST_F(Handler, BackendRefusalIsRejectedAndCached) {
  sink.reject = true;
  const Bytes req = encode(10, PickPlace{1});
  const Reply r = send("c", req);
  EXPECT_EQ(r.code, ErrorCode::kRejected);
  EXPECT_EQ(r.message, "rejected by fake");
  send("c", req);
  EXPECT_EQ(sink.submits, 1);
}

TEST_F(Handler, ReadOnlyCommandsBypassTheCache) {
  send("c", encode(11, GetState{}));
  send("c", encode(11, GetState{}));
  EXPECT_EQ(state.calls(), 2U);  // read twice: fresh state, and the cache stays for commands
  EXPECT_EQ(handler.cache().size(), 0U);
  EXPECT_EQ(handler.stats().cache_hits, 0U);
}

TEST_F(Handler, InvalidArgumentsNeverReachTheBackend) {
  MoveJ m = test::valid_movej();
  m.q[0] = std::numeric_limits<double>::quiet_NaN();
  const Reply r = send("c", encode(12, m));
  EXPECT_EQ(r.code, ErrorCode::kInvalidArgument);
  EXPECT_NE(r.message.find("args.q[0]"), std::string::npos);
  EXPECT_EQ(sink.submits, 0);
}

TEST_F(Handler, MalformedInputGetsAReplyWithoutId) {
  const Bytes junk = {0xde, 0xad, 0xbe, 0xef};
  const Reply r = send("c", junk);
  EXPECT_EQ(r.code, ErrorCode::kMalformed);
  EXPECT_FALSE(r.id.has_value());
  EXPECT_EQ(handler.stats().replies(ErrorCode::kMalformed), 1U);
}

TEST_F(Handler, BackendExceptionBecomesInternalError) {
  sink.throws = true;
  const Reply r = send("c", encode(13, PickPlace{0}));
  EXPECT_EQ(r.code, ErrorCode::kInternal);
  EXPECT_NE(r.message.find("fake sink exploded"), std::string::npos);
}

TEST_F(Handler, CacheEntriesExpireAndTheRequestRunsAgain) {
  auto now = std::chrono::steady_clock::now();
  handler.set_clock([&] { return now; });
  const Bytes req = encode(14, PickPlace{2});
  send("c", req);
  now += std::chrono::seconds{59};
  send("c", req);
  EXPECT_EQ(sink.submits, 1);
  now += std::chrono::seconds{2};  // 61 s after the first: the entry has expired
  send("c", req);
  EXPECT_EQ(sink.submits, 2);
}

}  // namespace
}  // namespace rcs::api
