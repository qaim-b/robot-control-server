// Encoding/decoding round trips and structural error handling of the msgpack protocol.
#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <limits>

#include "fakes.hpp"
#include "rcs/api/codec.hpp"

namespace rcs::api {
namespace {

using test::Msg;
using test::request_header;

Request round_trip(const Request& in) {
  const Bytes b = encode_request(in);
  auto d = decode_request(b);
  EXPECT_TRUE(d) << d.error.message;
  return d ? *d.value : Request{};
}

TEST(Codec, EveryCommandRoundTrips) {
  MoveL ml;
  ml.pose.position = {0.4, -0.1, 0.3};
  ml.pose.orientation = Eigen::Quaterniond(0.7071067811865476, 0.0, 0.7071067811865476, 0.0);
  ml.speed_scale = 0.25;
  SetPayload sp;
  sp.mass = 1.75;
  sp.com = {0.01, -0.02, 0.05};

  const std::vector<Command> all = {
      test::valid_movej(),
      ml,
      PickPlace{11},
      RunJob{{3, 1, 4, 0, 5}},
      Stop{},
      EStop{},
      Reset{},
      sp,
      GetState{},
      Ping{},
  };
  ASSERT_EQ(all.size(), kNumCommandTypes);
  std::uint64_t id = 1;
  for (const auto& c : all) {
    Request r;
    r.id = id++ * 0x0123456789ULL;  // exercise multi-byte ids
    r.command = c;
    EXPECT_EQ(round_trip(r), r) << command_name(command_type(c));
  }
}

TEST(Codec, ExtremeIdsRoundTrip) {
  for (std::uint64_t id : {std::uint64_t{0}, std::uint64_t{127}, std::uint64_t{128},
                           std::numeric_limits<std::uint64_t>::max()}) {
    Request r;
    r.id = id;
    r.command = Ping{};
    EXPECT_EQ(round_trip(r).id, id);
  }
}

TEST(Codec, StateRoundTrips) {
  RobotStateSnapshot s = test::FakeState{}.snapshot();
  s.mode = RobotMode::kEStop;
  s.fault_code = 42;
  s.timestamp_ns = std::numeric_limits<std::uint64_t>::max();
  auto d = decode_state(encode_state(s));
  ASSERT_TRUE(d) << d.error.message;
  EXPECT_EQ(*d.value, s);
}

TEST(Codec, StateWithSceneItemsRoundTrips) {
  RobotStateSnapshot s = test::FakeState{}.snapshot();
  s.num_items = 3;
  s.held_item = 2;
  s.items[0] = {0.1, 0.2, 0.3, 1.0, 0.0, 0.0, 0.0};
  s.items[1] = {-0.5, 0.25, 0.9, 0.0, 0.0, 0.0, 1.0};
  s.items[2] = {0.0, -0.0, 1e-9, 0.5, 0.5, 0.5, 0.5};
  auto d = decode_state(encode_state(s));
  ASSERT_TRUE(d) << d.error.message;
  EXPECT_EQ(*d.value, s);
  EXPECT_EQ(d.value->held_item, 2);

  s.held_item = -1;
  d = decode_state(encode_state(s));
  ASSERT_TRUE(d) << d.error.message;
  EXPECT_EQ(d.value->held_item, -1);

  // Without a scene the keys are not sent: an M4 state, byte for byte.
  RobotStateSnapshot none = test::FakeState{}.snapshot();
  RobotStateSnapshot with_junk = none;
  with_junk.held_item = 5;  // ignored when num_items == 0
  EXPECT_EQ(encode_state(none), encode_state(with_junk));
  d = decode_state(encode_state(none));
  ASSERT_TRUE(d);
  EXPECT_EQ(d.value->num_items, 0U);
  EXPECT_EQ(d.value->held_item, -1);
}

TEST(Codec, MalformedSceneItemsAreRejected) {
  // A state map with every M4 field, then `items` written by `items` and `held_item` = `held`.
  auto state = [](const std::function<void(test::Msg&)>& items, std::int64_t held) {
    test::Msg m;
    m.map(3).str("schema_version").u(kSchemaVersion).str("type").str("state").str("state");
    m.map(10).str("sequence").u(1).str("timestamp_ns").u(2).str("mode").u(0);
    m.str("fault_code").u(0).str("job_id").u(0);
    for (const char* key : {"q", "qd", "tau"}) {
      m.str(key).array(6);
      for (int j = 0; j < 6; ++j) m.d(0.0);
    }
    m.str("items");
    items(m);
    m.str("held_item").i(held);
    return m.bytes();
  };
  auto pose = [](test::Msg& m) {
    m.array(7);
    for (int k = 0; k < 7; ++k) m.d(0.5);
  };
  // Well-formed first, so the cases below fail for the reason they name.
  auto ok = decode_state(state([&](test::Msg& m) { pose(m.array(1)); }, 0));
  ASSERT_TRUE(ok) << ok.error.message;
  EXPECT_EQ(ok.value->num_items, 1U);

  EXPECT_FALSE(decode_state(state([](test::Msg& m) { m.u(3); }, -1)));
  EXPECT_FALSE(decode_state(state(
      [](test::Msg& m) {
        m.array(1).array(6);
        for (int k = 0; k < 6; ++k) m.d(0.0);
      },
      -1)));
  EXPECT_FALSE(decode_state(
      state([](test::Msg& m) { m.array(1).array(7).d(0).d(0).d(0).str("x").d(0).d(0).d(0); },
            -1)));
  EXPECT_FALSE(decode_state(state(
      [&](test::Msg& m) {
        m.array(17);
        for (int i = 0; i < 17; ++i) pose(m);
      },
      -1)));
  EXPECT_FALSE(decode_state(state([&](test::Msg& m) { pose(m.array(1)); }, -2)));
  EXPECT_FALSE(decode_state(state([&](test::Msg& m) { pose(m.array(1)); }, 16)));
}

// Found by libFuzzer (tests/api/fuzz/regressions/state_reply_tau_2pow64.msgpack): msgpack-cxx's
// pack_double() evaluated uint64_t(2^64), which is undefined behaviour. Floats are now always
// written as msgpack float64 (0xcb), whatever their value.
TEST(Codec, FloatsAreAlwaysFloat64EvenWhenIntegral) {
  RobotStateSnapshot s{};
  s.q = {0.0, -0.0, 1.0, -1.0, 0x1p63, -0x1p63};
  s.tau = {0x1p64,
           -0x1p64,
           1e300,
           std::numeric_limits<double>::max(),
           std::numeric_limits<double>::denorm_min(),
           3.0};
  const Bytes b = encode_state(s);
  auto d = decode_state(b);
  ASSERT_TRUE(d) << d.error.message;
  EXPECT_EQ(*d.value, s);
  EXPECT_TRUE(std::signbit(d.value->q[1])) << "-0.0 must keep its sign";
  // 18 joint values (q, qd, tau), each a 9-byte float64.
  EXPECT_EQ(std::count(b.begin(), b.end(), std::uint8_t{0xcb}), 18);
}

TEST(Codec, EveryReplyKindRoundTrips) {
  std::vector<Reply> replies(6);
  replies[0].id = 1;  // OK, no result
  replies[1].id = 2;
  replies[1].result = JobAccepted{99};
  replies[2].id = 3;
  replies[2].result = test::FakeState{}.snapshot();
  replies[3].id = 4;
  replies[3].result = Pong{123456789};
  replies[4].id = 5;
  replies[4].code = ErrorCode::kBusy;
  replies[4].message = "queue full";
  replies[5].code = ErrorCode::kMalformed;  // no id: request was unreadable
  replies[5].message = "not valid msgpack";
  for (const auto& r : replies) {
    auto d = decode_reply(encode_reply(r));
    ASSERT_TRUE(d) << d.error.message;
    EXPECT_EQ(*d.value, r);
  }
}

TEST(Codec, UnknownReplyCodeIsSurfacedNotDropped) {
  const Bytes b = Msg{}
                      .map(4)
                      .str("schema_version")
                      .u(1)
                      .str("id")
                      .u(9)
                      .str("code")
                      .u(200)
                      .str("message")
                      .str("from the future")
                      .bytes();
  auto d = decode_reply(b);
  ASSERT_TRUE(d);
  EXPECT_EQ(d.value->code, ErrorCode::kInternal);
  EXPECT_NE(d.value->message.find("unknown error code 200"), std::string::npos);
}

TEST(Codec, AcceptsIntegersWhereNumbersAreExpected) {
  // Python's msgpack packs 0 and 1 as ints; they must be accepted as doubles.
  const Bytes b = request_header(4, 5, "MoveJ")
                      .str("args")
                      .map(2)
                      .str("q")
                      .array(6)
                      .u(0)
                      .i(-1)
                      .u(1)
                      .d(0.5)
                      .u(0)
                      .u(0)
                      .str("speed_scale")
                      .u(1)
                      .bytes();
  auto d = decode_request(b);
  ASSERT_TRUE(d) << d.error.message;
  const auto& mj = std::get<MoveJ>(d.value->command);
  EXPECT_EQ(mj.q[1], -1.0);
  EXPECT_EQ(mj.speed_scale, 1.0);
}

TEST(Codec, UnknownFieldsAreIgnoredAndArgsAreOptionalForNoArgCommands) {
  auto a = decode_request(request_header(4, 1, "Ping").str("future_field").str("x").bytes());
  ASSERT_TRUE(a) << a.error.message;
  auto b = decode_request(request_header(4, 2, "Stop").str("args").nil().bytes());
  ASSERT_TRUE(b) << b.error.message;
  EXPECT_TRUE(std::holds_alternative<Stop>(b.value->command));
}

TEST(Codec, NanDecodesStructurallyAndIsLeftToValidation) {
  MoveJ m = test::valid_movej();
  m.q[3] = std::numeric_limits<double>::quiet_NaN();
  auto d = decode_request(test::encode(1, m));
  ASSERT_TRUE(d);
  EXPECT_TRUE(std::isnan(std::get<MoveJ>(d.value->command).q[3]));
}

// ---- structural errors ------------------------------------------------------------------
struct BadCase {
  const char* name;
  Bytes bytes;
  ErrorCode code;
  std::optional<std::uint64_t> id;
  const char* message_contains;
};

class CodecErrors : public ::testing::TestWithParam<BadCase> {};

TEST_P(CodecErrors, ReportsTheRightCodeAndKeepsTheId) {
  const auto& c = GetParam();
  auto d = decode_request(c.bytes);
  ASSERT_FALSE(d) << c.name;
  EXPECT_EQ(d.error.code, c.code) << c.name << ": " << d.error.message;
  EXPECT_EQ(d.error.id, c.id) << c.name;
  EXPECT_NE(d.error.message.find(c.message_contains), std::string::npos)
      << c.name << ": message was '" << d.error.message << "'";
}

Bytes truncated_movej() {
  Bytes b = test::encode(3, test::valid_movej());
  b.resize(b.size() - 5);
  return b;
}

Bytes with_trailing_byte() {
  Bytes b = test::encode(3, Ping{});
  b.push_back(0x00);
  return b;
}

Bytes deeply_nested(int depth) {
  Msg m;
  for (int i = 0; i < depth; ++i) m.array(1);
  return m.u(1).bytes();
}

INSTANTIATE_TEST_SUITE_P(
    Protocol, CodecErrors,
    ::testing::Values(
        BadCase{"empty", {}, ErrorCode::kMalformed, std::nullopt, "empty"},
        BadCase{"reserved byte 0xc1", {0xc1}, ErrorCode::kMalformed, std::nullopt, "msgpack"},
        BadCase{"truncated", truncated_movej(), ErrorCode::kMalformed, std::nullopt, "msgpack"},
        BadCase{"trailing byte", with_trailing_byte(), ErrorCode::kMalformed, std::nullopt,
                "trailing"},
        BadCase{"root is array", Msg{}.array(1).u(1).bytes(), ErrorCode::kMalformed, std::nullopt,
                "map"},
        BadCase{"missing id",
                Msg{}.map(2).str("schema_version").u(1).str("cmd").str("Ping").bytes(),
                ErrorCode::kMalformed, std::nullopt, "request.id is required"},
        BadCase{
            "negative id",
            Msg{}.map(3).str("schema_version").u(1).str("id").i(-4).str("cmd").str("Ping").bytes(),
            ErrorCode::kMalformed, std::nullopt, "non-negative integer"},
        BadCase{"duplicate id key",
                Msg{}
                    .map(4)
                    .str("id")
                    .u(1)
                    .str("id")
                    .u(2)
                    .str("schema_version")
                    .u(1)
                    .str("cmd")
                    .str("Ping")
                    .bytes(),
                ErrorCode::kMalformed, std::nullopt, "more than once"},
        BadCase{"missing schema_version",
                Msg{}.map(2).str("id").u(8).str("cmd").str("Ping").bytes(),
                ErrorCode::kBadSchemaVersion, 8, "schema_version is required"},
        BadCase{"future schema_version", request_header(3, 8, "Ping", 2).bytes(),
                ErrorCode::kBadSchemaVersion, 8, "not supported"},
        BadCase{"schema_version zero", request_header(3, 8, "Ping", 0).bytes(),
                ErrorCode::kBadSchemaVersion, 8, "not supported"},
        BadCase{"schema_version string",
                Msg{}
                    .map(3)
                    .str("schema_version")
                    .str("1")
                    .str("id")
                    .u(8)
                    .str("cmd")
                    .str("Ping")
                    .bytes(),
                ErrorCode::kBadSchemaVersion, 8, "str"},
        BadCase{"unknown command", request_header(3, 9, "Fly").bytes(), ErrorCode::kUnknownCommand,
                9, "unknown command 'Fly'"},
        BadCase{"command name is not ascii", request_header(3, 9, "Mov\xff\x01").bytes(),
                ErrorCode::kUnknownCommand, 9, "'Mov\?\?'"},
        BadCase{"cmd not a string",
                Msg{}.map(3).str("schema_version").u(1).str("id").u(9).str("cmd").u(1).bytes(),
                ErrorCode::kMalformed, 9, "cmd must be a string"},
        BadCase{"missing cmd", Msg{}.map(2).str("schema_version").u(1).str("id").u(9).bytes(),
                ErrorCode::kMalformed, 9, "cmd is required"},
        BadCase{"args not a map", request_header(4, 9, "Ping").str("args").array(0).bytes(),
                ErrorCode::kInvalidArgument, 9, "args must be a map"},
        BadCase{"MoveJ q too short",
                request_header(4, 9, "MoveJ")
                    .str("args")
                    .map(2)
                    .str("q")
                    .array(5)
                    .u(0)
                    .u(0)
                    .u(0)
                    .u(0)
                    .u(0)
                    .str("speed_scale")
                    .d(1)
                    .bytes(),
                ErrorCode::kInvalidArgument, 9, "args.q must have 6 elements"},
        BadCase{"MoveJ q element is a string",
                request_header(4, 9, "MoveJ")
                    .str("args")
                    .map(2)
                    .str("q")
                    .array(6)
                    .u(0)
                    .u(0)
                    .str("x")
                    .u(0)
                    .u(0)
                    .u(0)
                    .str("speed_scale")
                    .d(1)
                    .bytes(),
                ErrorCode::kInvalidArgument, 9, "args.q[2] must be a number"},
        BadCase{"MoveJ missing speed_scale",
                request_header(4, 9, "MoveJ")
                    .str("args")
                    .map(1)
                    .str("q")
                    .array(6)
                    .u(0)
                    .u(0)
                    .u(0)
                    .u(0)
                    .u(0)
                    .u(0)
                    .bytes(),
                ErrorCode::kInvalidArgument, 9, "args.speed_scale is required"},
        BadCase{"MoveL pose orientation wrong length",
                request_header(4, 9, "MoveL")
                    .str("args")
                    .map(2)
                    .str("pose")
                    .map(2)
                    .str("position")
                    .array(3)
                    .d(0.1)
                    .d(0)
                    .d(0.2)
                    .str("orientation")
                    .array(3)
                    .u(1)
                    .u(0)
                    .u(0)
                    .str("speed_scale")
                    .d(1)
                    .bytes(),
                ErrorCode::kInvalidArgument, 9, "args.pose.orientation must have 4 elements"},
        BadCase{"PickPlace negative box",
                request_header(4, 9, "PickPlace").str("args").map(1).str("box_id").i(-1).bytes(),
                ErrorCode::kInvalidArgument, 9, "args.box_id must be a non-negative integer"},
        BadCase{"PickPlace box id beyond uint32",
                request_header(4, 9, "PickPlace")
                    .str("args")
                    .map(1)
                    .str("box_id")
                    .u(1ULL << 40)
                    .bytes(),
                ErrorCode::kInvalidArgument, 9, "uint32"},
        BadCase{"RunJob box_ids not array",
                request_header(4, 9, "RunJob").str("args").map(1).str("box_ids").u(3).bytes(),
                ErrorCode::kInvalidArgument, 9, "args.box_ids must be an array"},
        BadCase{"nesting deeper than the limit", deeply_nested(100), ErrorCode::kMalformed,
                std::nullopt, "msgpack"},
        BadCase{"array header claims 4 billion elements", Bytes{0xdd, 0xff, 0xff, 0xff, 0xff},
                ErrorCode::kMalformed, std::nullopt, "msgpack"},
        BadCase{"str header claims 4 GB", Bytes{0xdb, 0xff, 0xff, 0xff, 0xff, 'a'},
                ErrorCode::kMalformed, std::nullopt, "msgpack"},
        BadCase{"oversized message", Bytes(DecodeLimits::kMaxMessageBytes + 1, 0xc0),
                ErrorCode::kMalformed, std::nullopt, "exceeds the limit"}),
    [](const auto& p) {
      std::string n = p.param.name;
      for (auto& ch : n) {
        if (!std::isalnum(static_cast<unsigned char>(ch))) ch = '_';
      }
      return n;
    });

TEST(Codec, Fnv1aMatchesReferenceVectors) {
  EXPECT_EQ(fnv1a64({}), 0xcbf29ce484222325ULL);
  const std::uint8_t a[] = {'a'};
  EXPECT_EQ(fnv1a64(a), 0xaf63dc4c8601ec8cULL);
}

TEST(Codec, EncodersReuseTheOutputBuffer) {
  Bytes out;
  encode_state(test::FakeState{}.snapshot(), out);
  const auto cap = out.capacity();
  const auto* data = out.data();
  for (int i = 0; i < 100; ++i) encode_state(test::FakeState{}.snapshot(), out);
  EXPECT_EQ(out.capacity(), cap);
  EXPECT_EQ(out.data(), data);  // no reallocation in steady state
}

}  // namespace
}  // namespace rcs::api
