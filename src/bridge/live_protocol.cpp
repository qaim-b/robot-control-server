#include "rcs/bridge/live_protocol.hpp"

#include <utility>

#include "rcs/bridge/json.hpp"

namespace rcs::bridge::live {

std::string_view to_string(Cmd cmd) noexcept {
  switch (cmd) {
    case Cmd::kSendJob:
      return "send_job";
    case Cmd::kStop:
      return "stop";
    case Cmd::kEStop:
      return "estop";
    case Cmd::kReset:
      return "reset";
  }
  return "?";
}

std::variant<Command, CommandError> parse_command(std::string_view text) {
  std::string why;
  const auto doc = json::parse(text, &why);
  if (!doc) return CommandError{{}, {}, code::kMalformed, "message is not JSON: " + why};
  if (!doc->is_object()) {
    return CommandError{{}, {}, code::kMalformed, "expected {type: \"command\", id, cmd}"};
  }
  const json::Value* id = doc->find("id");
  std::optional<std::string> id_str;
  if (id != nullptr && id->is_string()) id_str = id->string;
  const json::Value* type = doc->find("type");
  const json::Value* cmd = doc->find("cmd");
  if (type == nullptr || !type->is_string() || type->string != "command" || !id_str ||
      cmd == nullptr || !cmd->is_string()) {
    return CommandError{id_str, {}, code::kMalformed, "expected {type: \"command\", id, cmd}"};
  }

  Command c;
  c.id = *id_str;
  const std::string& name = cmd->string;
  if (name == "send_job") {
    c.cmd = Cmd::kSendJob;
  } else if (name == "stop") {
    c.cmd = Cmd::kStop;
  } else if (name == "estop") {
    c.cmd = Cmd::kEStop;
  } else if (name == "reset") {
    c.cmd = Cmd::kReset;
  } else {
    return CommandError{id_str, name, code::kUnknownCommand,
                        "unknown command " + json::quote(name)};
  }

  const json::Value* args = doc->find("args");
  if (args != nullptr && !args->is_null() && !args->is_object()) {
    return CommandError{id_str, name, code::kInvalidArgument, "args must be an object"};
  }
  if (c.cmd == Cmd::kSendJob) {
    const json::Value* item = args != nullptr ? args->find("item") : nullptr;
    if (item == nullptr || !item->is_string()) {
      return CommandError{id_str, name, code::kInvalidArgument, "args.item must be a string"};
    }
    c.item = item->string;
  }
  return c;
}

namespace {

void array6(json::Writer& w, const std::array<double, 6>& v, int decimals) {
  w.begin_array();
  for (double x : v) w.number(x, decimals);
  w.end_array();
}

}  // namespace

std::string hello(const HelloInfo& info) {
  std::string out;
  json::Writer w(out);
  w.begin_object()
      .key("type")
      .string("hello")
      .key("protocol")
      .string(kProtocol)
      .key("version")
      .integer(kVersion)
      .key("source")
      .string("bridge")
      .key("server")
      .string(info.server);
  w.key("scene").begin_object().key("bundle").string(info.scene_bundle).end_object();
  w.key("bodies").begin_array();
  for (auto name : Ur5eKinematics::body_names()) w.string(name);
  for (const auto& name : info.item_bodies) w.string(name);
  w.end_array();
  w.key("tool").boolean(true);

  w.key("channels").begin_array();
  w.begin_object().key("id").string("q");
  if (!info.q_limits_source.empty()) {
    w.key("limits").begin_object().key("lower");
    array6(w, info.q_lower, 6);
    w.key("upper");
    array6(w, info.q_upper, 6);
    w.key("source").string(info.q_limits_source).end_object();
  }
  w.key("source").string(info.channel_source).end_object();
  w.begin_object().key("id").string("qd").key("source").string(info.channel_source).end_object();
  w.begin_object().key("id").string("tau");
  if (!info.tau_limits_source.empty()) {
    std::array<double, 6> lower{};
    for (std::size_t i = 0; i < 6; ++i) lower[i] = -info.tau_limit[i];
    w.key("limits").begin_object().key("lower");
    array6(w, lower, 6);
    w.key("upper");
    array6(w, info.tau_limit, 6);
    w.key("source").string(info.tau_limits_source).end_object();
  }
  w.key("source").string(info.channel_source).end_object();
  w.end_array();

  w.key("items").begin_array();
  for (const auto& item : info.items) w.string(item);
  w.end_array();
  w.key("commands").begin_array();
  for (Cmd c : {Cmd::kSendJob, Cmd::kStop, Cmd::kEStop, Cmd::kReset}) w.string(to_string(c));
  w.end_array();
  w.end_object();
  return out;
}

std::string state(const StateFrame& f) {
  std::string out;
  out.reserve(1024);
  json::Writer w(out);
  w.begin_object().key("type").string("state").key("t").number(f.t, 6).key("seq").uinteger(f.seq);
  w.key("poses").begin_array();
  if (f.fk != nullptr) {
    for (const BodyPose& b : f.fk->bodies) {
      w.number(b.position.x(), 6).number(b.position.y(), 6).number(b.position.z(), 6);
      w.number(b.orientation.w(), 7).number(b.orientation.x(), 7);
      w.number(b.orientation.y(), 7).number(b.orientation.z(), 7);
    }
  }
  for (const ItemPose& p : f.items) {
    w.number(p[0], 6).number(p[1], 6).number(p[2], 6);
    w.number(p[3], 7).number(p[4], 7).number(p[5], 7).number(p[6], 7);
  }
  w.end_array();
  if (f.fk != nullptr) {
    w.key("tool").begin_array();
    w.number(f.fk->tcp.x(), 6).number(f.fk->tcp.y(), 6).number(f.fk->tcp.z(), 6);
    w.end_array();
  }
  w.key("ch").begin_object().key("q");
  array6(w, f.q, 6);
  w.key("qd");
  array6(w, f.qd, 6);
  w.key("tau");
  array6(w, f.tau, 4);
  w.end_object().end_object();
  return out;
}

std::string status(double t, std::string_view state_name, const std::optional<JobInfo>& job,
                   const std::optional<std::string>& fault) {
  std::string out;
  json::Writer w(out);
  w.begin_object().key("type").string("status").key("t").number(t, 6);
  w.key("state").string(state_name);
  // No "loop": the API does not report control-loop timing (see docs/bridge.md).
  w.key("job");
  if (job) {
    w.begin_object()
        .key("id")
        .string(job->id)
        .key("item")
        .string(job->item)
        .key("phase")
        .string(job->phase)
        .key("progress")
        .null()
        .end_object();
  } else {
    w.null();
  }
  w.key("fault");
  if (fault) {
    w.string(*fault);
  } else {
    w.null();
  }
  w.end_object();
  return out;
}

std::string event(double t, std::string_view kind, std::string_view label) {
  std::string out;
  json::Writer w(out);
  w.begin_object()
      .key("type")
      .string("event")
      .key("t")
      .number(t, 6)
      .key("kind")
      .string(kind)
      .key("label")
      .string(label)
      .end_object();
  return out;
}

std::string ack(std::string_view id, Cmd cmd, const std::optional<std::string>& job) {
  std::string out;
  json::Writer w(out);
  w.begin_object().key("type").string("ack").key("id").string(id).key("cmd").string(to_string(cmd));
  if (job) w.key("job").string(*job);
  w.end_object();
  return out;
}

std::string error(const std::optional<std::string>& id, const std::optional<std::string>& cmd,
                  std::string_view error_code, std::string_view message) {
  std::string out;
  json::Writer w(out);
  w.begin_object().key("type").string("error").key("id");
  if (id) {
    w.string(*id);
  } else {
    w.null();
  }
  w.key("cmd");
  if (cmd) {
    w.string(*cmd);
  } else {
    w.null();
  }
  w.key("code").string(error_code).key("message").string(message).end_object();
  return out;
}

}  // namespace rcs::bridge::live
