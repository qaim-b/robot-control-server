// The live-viewer messages (amc viewer/FORMAT.md section 3): command parsing and the shape of
// every message the bridge sends.
#include <gtest/gtest.h>

#include <variant>

#include "rcs/bridge/json.hpp"
#include "rcs/bridge/live_protocol.hpp"

namespace {

using namespace rcs::bridge;

live::CommandError error_of(std::string_view text) {
  auto r = live::parse_command(text);
  EXPECT_TRUE(std::holds_alternative<live::CommandError>(r)) << text;
  return std::holds_alternative<live::CommandError>(r) ? std::get<live::CommandError>(r)
                                                       : live::CommandError{};
}

TEST(LiveProtocol, ParsesTheFourCommands) {
  auto r = live::parse_command(
      R"({"type": "command", "id": "c12", "cmd": "send_job", "args": {"item": "box_11"}})");
  ASSERT_TRUE(std::holds_alternative<live::Command>(r));
  auto c = std::get<live::Command>(r);
  EXPECT_EQ(c.id, "c12");
  EXPECT_EQ(c.cmd, live::Cmd::kSendJob);
  EXPECT_EQ(c.item, "box_11");
  for (auto [text, cmd] :
       {std::pair{R"({"type":"command","id":"c13","cmd":"estop"})", live::Cmd::kEStop},
        std::pair{R"({"type":"command","id":"c14","cmd":"stop","args":null})", live::Cmd::kStop},
        std::pair{R"({"type":"command","id":"c15","cmd":"reset","args":{}})", live::Cmd::kReset}}) {
    r = live::parse_command(text);
    ASSERT_TRUE(std::holds_alternative<live::Command>(r)) << text;
    EXPECT_EQ(std::get<live::Command>(r).cmd, cmd);
  }
}

TEST(LiveProtocol, ErrorsCarryTheIdWhenReadable) {
  auto e = error_of("not json");
  EXPECT_EQ(e.code, live::code::kMalformed);
  EXPECT_FALSE(e.id);
  e = error_of(R"({"type":"command","id":7,"cmd":"estop"})");
  EXPECT_EQ(e.code, live::code::kMalformed);
  EXPECT_FALSE(e.id);
  e = error_of(R"({"type":"hello","id":"c1","cmd":"estop"})");
  EXPECT_EQ(e.code, live::code::kMalformed);
  EXPECT_EQ(e.id, "c1");
  e = error_of(R"({"type":"command","id":"c1"})");
  EXPECT_EQ(e.code, live::code::kMalformed);
  e = error_of(R"([1,2])");
  EXPECT_EQ(e.code, live::code::kMalformed);
  e = error_of(R"({"type":"command","id":"c2","cmd":"dance"})");
  EXPECT_EQ(e.code, live::code::kUnknownCommand);
  EXPECT_EQ(e.cmd, "dance");
  e = error_of(R"({"type":"command","id":"c3","cmd":"send_job"})");
  EXPECT_EQ(e.code, live::code::kInvalidArgument);
  e = error_of(R"({"type":"command","id":"c4","cmd":"send_job","args":{"item":3}})");
  EXPECT_EQ(e.code, live::code::kInvalidArgument);
  e = error_of(R"({"type":"command","id":"c5","cmd":"stop","args":[1]})");
  EXPECT_EQ(e.code, live::code::kInvalidArgument);

  const auto parsed = json::parse(live::error(error_of("{")));
  ASSERT_TRUE(parsed);
  EXPECT_EQ(parsed->find("type")->string, "error");
  EXPECT_TRUE(parsed->find("id")->is_null());
  EXPECT_TRUE(parsed->find("cmd")->is_null());
  EXPECT_EQ(parsed->find("code")->string, "malformed");
}

TEST(LiveProtocol, HelloHasEveryFieldTheViewerReads) {
  live::HelloInfo info;
  info.server = "rcs-bridge test";
  info.scene_bundle = "data/seed0/bundle.json";
  info.items = {"box_00", "box_11"};
  info.channel_source = "test";
  info.q_lower.fill(-1.0);
  info.q_upper.fill(1.0);
  info.q_limits_source = "limits";
  const auto h = json::parse(live::hello(info));
  ASSERT_TRUE(h);
  EXPECT_EQ(h->find("type")->string, "hello");
  EXPECT_EQ(h->find("protocol")->string, "amc-live");
  EXPECT_EQ(h->find("version")->number, 1.0);
  EXPECT_EQ(h->find("source")->string, "bridge");
  EXPECT_EQ(h->find("scene")->find("bundle")->string, "data/seed0/bundle.json");
  ASSERT_EQ(h->find("bodies")->items.size(), 7U);
  EXPECT_EQ(h->find("bodies")->items[0].string, "shoulder_link");
  EXPECT_EQ(h->find("bodies")->items[6].string, "suction_tool");
  EXPECT_TRUE(h->find("tool")->boolean);
  const auto& ch = h->find("channels")->items;
  ASSERT_EQ(ch.size(), 3U);
  EXPECT_EQ(ch[0].find("id")->string, "q");
  EXPECT_EQ(ch[0].find("limits")->find("lower")->items.size(), 6U);
  EXPECT_EQ(ch[1].find("id")->string, "qd");
  EXPECT_EQ(ch[2].find("id")->string, "tau");
  EXPECT_EQ(ch[2].find("limits"), nullptr);  // no tau limits given
  EXPECT_EQ(h->find("items")->items.size(), 2U);
  ASSERT_EQ(h->find("commands")->items.size(), 4U);
  EXPECT_EQ(h->find("commands")->items[0].string, "send_job");
}

TEST(LiveProtocol, StateCarriesSevenPosesToolAndChannels) {
  Ur5eKinematics::Result fk;
  std::array<double, 6> q{0.1, -1.0, 1.2, 0.0, 0.3, -0.2};
  Ur5eKinematics::compute(q, fk);
  live::StateFrame f;
  f.t = 12.3456789;
  f.seq = 42;
  f.fk = &fk;
  f.q = q;
  const auto s = json::parse(live::state(f));
  ASSERT_TRUE(s);
  EXPECT_EQ(s->find("type")->string, "state");
  EXPECT_DOUBLE_EQ(s->find("t")->number, 12.345679);
  EXPECT_EQ(s->find("seq")->number, 42.0);
  EXPECT_EQ(s->find("poses")->items.size(), 7U * 7U);
  EXPECT_EQ(s->find("tool")->items.size(), 3U);
  for (const char* id : {"q", "qd", "tau"}) {
    EXPECT_EQ(s->find("ch")->find(id)->items.size(), 6U) << id;
  }
  EXPECT_DOUBLE_EQ(s->find("ch")->find("q")->items[2].number, 1.2);
}

TEST(LiveProtocol, StatusEventAckShapes) {
  auto st = json::parse(
      live::status(1.5, "moving", live::JobInfo{"J7", "box_11", "Moving"}, std::nullopt));
  ASSERT_TRUE(st);
  EXPECT_EQ(st->find("state")->string, "moving");
  EXPECT_EQ(st->find("job")->find("id")->string, "J7");
  EXPECT_TRUE(st->find("job")->find("progress")->is_null());
  EXPECT_TRUE(st->find("fault")->is_null());
  EXPECT_EQ(st->find("loop"), nullptr);
  st = json::parse(live::status(2.0, "fault", std::nullopt, std::string("fault code 3")));
  EXPECT_TRUE(st->find("job")->is_null());
  EXPECT_EQ(st->find("fault")->string, "fault code 3");

  const auto ev = json::parse(live::event(4.21, "stop", "Emergency stop"));
  EXPECT_EQ(ev->find("type")->string, "event");
  EXPECT_EQ(ev->find("kind")->string, "stop");
  EXPECT_DOUBLE_EQ(ev->find("t")->number, 4.21);

  const auto ack = json::parse(live::ack("c12", live::Cmd::kSendJob, std::string("J7")));
  EXPECT_EQ(ack->find("type")->string, "ack");
  EXPECT_EQ(ack->find("cmd")->string, "send_job");
  EXPECT_EQ(ack->find("job")->string, "J7");
  EXPECT_EQ(json::parse(live::ack("c13", live::Cmd::kEStop))->find("job"), nullptr);
}

}  // namespace
