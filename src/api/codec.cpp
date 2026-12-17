// msgpack wire format of the API. See docs/protocol.md for the field tables.
//
// Decoding walks the msgpack object tree by hand (no msgpack `as<T>()` conversions) so that
// every type mismatch becomes a precise error message instead of an exception, and so that the
// accepted shapes are exactly the documented ones.
#include "rcs/api/codec.hpp"

#include <algorithm>
#include <bit>
#include <exception>
#include <limits>
#include <msgpack.hpp>
#include <string_view>

namespace rcs::api {

namespace {

// ------------------------------------------------------------------------------------------
// Encoding helpers
// ------------------------------------------------------------------------------------------
struct ByteWriter {
  Bytes* out;
  void write(const char* p, std::size_t n) {
    const auto* b = reinterpret_cast<const std::uint8_t*>(p);
    out->insert(out->end(), b, b + n);
  }
};
// msgpack packer plus pack_f64(), which always writes a msgpack float64.
//
// msgpack-cxx's own pack_double() packs integral values as integers, and its range check
// `d <= double(UINT64_MAX)` lets d == 2^64 through to `uint64_t(d)`, which is undefined
// behaviour. libFuzzer + UBSan found this by re-encoding a state reply with tau = 2^64
// (tests/api/fuzz/regressions/). Writing float64 ourselves avoids the library path and gives
// each float field a single wire type.
class Packer : public msgpack::packer<ByteWriter> {
 public:
  explicit Packer(ByteWriter& w) : msgpack::packer<ByteWriter>(w), w_(w) {}

  void pack_f64(double d) {
    const auto bits = std::bit_cast<std::uint64_t>(d);
    char buf[9];
    buf[0] = static_cast<char>(0xcb);
    for (int i = 0; i < 8; ++i) buf[1 + i] = static_cast<char>((bits >> (56 - 8 * i)) & 0xffU);
    w_.write(buf, sizeof buf);
  }

 private:
  ByteWriter& w_;
};

void pack_str(Packer& pk, std::string_view s) {
  const auto n = static_cast<std::uint32_t>(s.size());
  pk.pack_str(n);
  pk.pack_str_body(s.data(), n);
}

void pack_doubles(Packer& pk, const double* v, std::size_t n) {
  pk.pack_array(static_cast<std::uint32_t>(n));
  for (std::size_t i = 0; i < n; ++i) pk.pack_f64(v[i]);
}

void pack_state_map(Packer& pk, const RobotStateSnapshot& s) {
  const std::uint32_t items =
      std::min<std::uint32_t>(s.num_items, static_cast<std::uint32_t>(kMaxStateItems));
  pk.pack_map(items > 0 ? 10 : 8);
  pack_str(pk, "sequence");
  pk.pack_uint64(s.sequence);
  pack_str(pk, "timestamp_ns");
  pk.pack_uint64(s.timestamp_ns);
  pack_str(pk, "mode");
  pk.pack_uint8(static_cast<std::uint8_t>(s.mode));
  pack_str(pk, "fault_code");
  pk.pack_uint32(s.fault_code);
  pack_str(pk, "job_id");
  pk.pack_uint64(s.job_id);
  pack_str(pk, "q");
  pack_doubles(pk, s.q.data(), kNumJoints);
  pack_str(pk, "qd");
  pack_doubles(pk, s.qd.data(), kNumJoints);
  pack_str(pk, "tau");
  pack_doubles(pk, s.tau.data(), kNumJoints);
  if (items > 0) {  // M5, additive: only with a scene
    pack_str(pk, "items");
    pk.pack_array(items);
    for (std::uint32_t i = 0; i < items; ++i) {
      pack_doubles(pk, s.items[i].data(), s.items[i].size());
    }
    pack_str(pk, "held_item");
    pk.pack_int32(s.held_item);
  }
}

struct ArgsPacker {
  Packer& pk;

  void operator()(const MoveJ& c) const {
    pk.pack_map(2);
    pack_str(pk, "q");
    pack_doubles(pk, c.q.data(), kNumJoints);
    pack_str(pk, "speed_scale");
    pk.pack_f64(c.speed_scale);
  }
  void operator()(const MoveL& c) const {
    pk.pack_map(2);
    pack_str(pk, "pose");
    pk.pack_map(2);
    pack_str(pk, "position");
    pack_doubles(pk, c.pose.position.data(), 3);
    pack_str(pk, "orientation");  // [w, x, y, z]
    const double wxyz[4] = {c.pose.orientation.w(), c.pose.orientation.x(), c.pose.orientation.y(),
                            c.pose.orientation.z()};
    pack_doubles(pk, wxyz, 4);
    pack_str(pk, "speed_scale");
    pk.pack_f64(c.speed_scale);
  }
  void operator()(const PickPlace& c) const {
    pk.pack_map(1);
    pack_str(pk, "box_id");
    pk.pack_uint32(c.box_id);
  }
  void operator()(const RunJob& c) const {
    pk.pack_map(1);
    pack_str(pk, "box_ids");
    pk.pack_array(static_cast<std::uint32_t>(c.box_ids.size()));
    for (auto id : c.box_ids) pk.pack_uint32(id);
  }
  void operator()(const SetPayload& c) const {
    pk.pack_map(2);
    pack_str(pk, "mass");
    pk.pack_f64(c.mass);
    pack_str(pk, "com");
    pack_doubles(pk, c.com.data(), 3);
  }
  template <class T>
  void operator()(const T&) const {
    pk.pack_map(0);  // Stop, EStop, Reset, GetState, Ping: no arguments
  }
};

struct ResultPacker {
  Packer& pk;
  void operator()(const std::monostate&) const { pk.pack_map(0); }
  void operator()(const JobAccepted& r) const {
    pk.pack_map(1);
    pack_str(pk, "job_id");
    pk.pack_uint64(r.job_id);
  }
  void operator()(const RobotStateSnapshot& s) const {
    pk.pack_map(1);
    pack_str(pk, "state");
    pack_state_map(pk, s);
  }
  void operator()(const Pong& p) const {
    pk.pack_map(1);
    pack_str(pk, "server_time_ns");
    pk.pack_uint64(p.server_time_ns);
  }
};

// ------------------------------------------------------------------------------------------
// Decoding helpers
// ------------------------------------------------------------------------------------------
using msgpack::object;
namespace mt = msgpack::type;

bool is_key(const object& k, std::string_view key) noexcept {
  return k.type == mt::STR && std::string_view(k.via.str.ptr, k.via.str.size) == key;
}

// Make an untrusted string safe to echo inside an error message: printable ASCII only (a reply's
// `message` must be valid UTF-8, e.g. for Python's msgpack with raw=False), at most 64 chars.
std::string printable(std::string_view s) {
  std::string out;
  const std::size_t n = std::min<std::size_t>(s.size(), 64);
  out.reserve(n + 3);
  for (std::size_t i = 0; i < n; ++i) {
    const auto c = static_cast<unsigned char>(s[i]);
    out.push_back(c >= 0x20 && c < 0x7f ? static_cast<char>(c) : '?');
  }
  if (s.size() > n) out += "...";
  return out;
}

const char* type_name(const object& o) noexcept {
  switch (o.type) {
    case mt::NIL:
      return "nil";
    case mt::BOOLEAN:
      return "bool";
    case mt::POSITIVE_INTEGER:
      return "uint";
    case mt::NEGATIVE_INTEGER:
      return "int";
    case mt::FLOAT32:
      return "float32";
    case mt::FLOAT64:
      return "float64";
    case mt::STR:
      return "str";
    case mt::BIN:
      return "bin";
    case mt::ARRAY:
      return "array";
    case mt::MAP:
      return "map";
    case mt::EXT:
      return "ext";
  }
  return "unknown";
}

// A view of a msgpack map with typed, error-reporting field accessors. `path` prefixes error
// messages ("args", "args.pose", ...). The first error wins and later accessors are no-ops.
class Fields {
 public:
  Fields(const object* map, std::string path) : map_(map), path_(std::move(path)) {}

  bool ok() const noexcept { return error_.empty(); }
  const std::string& error() const noexcept { return error_; }

  // Value for `key`; nullptr if absent (an error if `required`) or duplicated (always an error).
  const object* get(std::string_view key, bool required) {
    if (!ok()) return nullptr;
    const object* found = nullptr;
    if (map_ != nullptr) {
      const auto& m = map_->via.map;
      for (std::uint32_t i = 0; i < m.size; ++i) {
        if (!is_key(m.ptr[i].key, key)) continue;
        if (found != nullptr) {
          fail(key, "appears more than once");
          return nullptr;
        }
        found = &m.ptr[i].val;
      }
    }
    if (found == nullptr && required) fail(key, "is required");
    return found;
  }

  bool number(std::string_view key, double& out) {
    const object* o = get(key, true);
    if (o == nullptr) return false;
    if (!to_double(*o, out))
      return fail(key, std::string("must be a number, got ") + type_name(*o));
    return true;
  }

  bool u64(std::string_view key, std::uint64_t& out) {
    const object* o = get(key, true);
    if (o == nullptr) return false;
    if (o->type != mt::POSITIVE_INTEGER) {
      return fail(key, std::string("must be a non-negative integer, got ") + type_name(*o));
    }
    out = o->via.u64;
    return true;
  }

  bool u32(std::string_view key, std::uint32_t& out) {
    std::uint64_t v = 0;
    if (!u64(key, v)) return false;
    if (v > std::numeric_limits<std::uint32_t>::max()) return fail(key, "does not fit in uint32");
    out = static_cast<std::uint32_t>(v);
    return true;
  }

  // Fixed-length array of numbers.
  bool numbers(std::string_view key, double* out, std::size_t n) {
    const object* o = get(key, true);
    if (o == nullptr) return false;
    if (o->type != mt::ARRAY) {
      return fail(key, std::string("must be an array, got ") + type_name(*o));
    }
    if (o->via.array.size != n) {
      return fail(key, "must have " + std::to_string(n) + " elements, got " +
                           std::to_string(o->via.array.size));
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (!to_double(o->via.array.ptr[i], out[i])) {
        return fail(key, "[" + std::to_string(i) + "] must be a number, got " +
                             type_name(o->via.array.ptr[i]));
      }
    }
    return true;
  }

  bool u32_list(std::string_view key, std::vector<std::uint32_t>& out) {
    const object* o = get(key, true);
    if (o == nullptr) return false;
    if (o->type != mt::ARRAY) {
      return fail(key, std::string("must be an array, got ") + type_name(*o));
    }
    out.clear();
    out.reserve(o->via.array.size);
    for (std::uint32_t i = 0; i < o->via.array.size; ++i) {
      const object& e = o->via.array.ptr[i];
      if (e.type != mt::POSITIVE_INTEGER || e.via.u64 > std::numeric_limits<std::uint32_t>::max()) {
        return fail(key, "[" + std::to_string(i) + "] must be a uint32, got " + type_name(e));
      }
      out.push_back(static_cast<std::uint32_t>(e.via.u64));
    }
    return true;
  }

  // Nested map; on success `out` reads from it.
  bool submap(std::string_view key, Fields& out) {
    const object* o = get(key, true);
    if (o == nullptr) return false;
    if (o->type != mt::MAP) return fail(key, std::string("must be a map, got ") + type_name(*o));
    out = Fields(o, path_ + "." + std::string(key));
    return true;
  }

  bool fail(std::string_view key, const std::string& what) {
    // "args.q must be ..." but "args.q[2] must be ..." for an element.
    if (ok()) error_ = path_ + "." + std::string(key) + (what.starts_with('[') ? "" : " ") + what;
    return false;
  }

  // Take over the error of a nested map's accessor.
  bool adopt(const Fields& inner) {
    if (ok()) error_ = inner.error();
    return false;
  }

  static bool to_double(const object& o, double& out) noexcept {
    switch (o.type) {
      case mt::POSITIVE_INTEGER:
        out = static_cast<double>(o.via.u64);
        return true;
      case mt::NEGATIVE_INTEGER:
        out = static_cast<double>(o.via.i64);
        return true;
      case mt::FLOAT32:
      case mt::FLOAT64:
        out = o.via.f64;
        return true;
      default:
        return false;
    }
  }

 private:
  const object* map_;
  std::string path_;
  std::string error_;
};

// Parse exactly one msgpack object spanning all of `bytes`, within DecodeLimits.
// Returns an error message, or empty on success.
std::string unpack_one(ByteView bytes, msgpack::object_handle& oh) {
  if (bytes.empty()) return "empty message";
  if (bytes.size() > DecodeLimits::kMaxMessageBytes) {
    return "message of " + std::to_string(bytes.size()) + " bytes exceeds the limit of " +
           std::to_string(DecodeLimits::kMaxMessageBytes);
  }
  const msgpack::unpack_limit limit(DecodeLimits::kMaxArrayLength, DecodeLimits::kMaxMapEntries,
                                    DecodeLimits::kMaxStringBytes, DecodeLimits::kMaxBinBytes,
                                    DecodeLimits::kMaxExtBytes, DecodeLimits::kMaxDepth);
  std::size_t offset = 0;
  try {
    oh = msgpack::unpack(reinterpret_cast<const char*>(bytes.data()), bytes.size(), offset, nullptr,
                         nullptr, limit);
  } catch (const std::exception& e) {
    return std::string("not valid msgpack (") + e.what() + ")";
  }
  if (offset != bytes.size()) {
    return std::to_string(bytes.size() - offset) + " trailing bytes after the msgpack object";
  }
  return {};
}

bool decode_state_map(Fields& f, RobotStateSnapshot& s) {
  std::uint32_t mode = 0;
  if (!f.u64("sequence", s.sequence) || !f.u64("timestamp_ns", s.timestamp_ns) ||
      !f.u32("mode", mode) || !f.u32("fault_code", s.fault_code) || !f.u64("job_id", s.job_id) ||
      !f.numbers("q", s.q.data(), kNumJoints) || !f.numbers("qd", s.qd.data(), kNumJoints) ||
      !f.numbers("tau", s.tau.data(), kNumJoints)) {
    return false;
  }
  if (mode >= kNumRobotModes) return f.fail("mode", "is not a known RobotMode");
  s.mode = static_cast<RobotMode>(mode);

  // M5, optional: the scene's items and the held one.
  const object* items = f.get("items", false);
  if (!f.ok()) return false;
  if (items != nullptr) {
    if (items->type != mt::ARRAY) {
      return f.fail("items", std::string("must be an array, got ") + type_name(*items));
    }
    if (items->via.array.size > kMaxStateItems) {
      return f.fail("items", "has more than " + std::to_string(kMaxStateItems) + " entries");
    }
    for (std::uint32_t i = 0; i < items->via.array.size; ++i) {
      const object& e = items->via.array.ptr[i];
      const std::string at = "[" + std::to_string(i) + "]";
      if (e.type != mt::ARRAY || e.via.array.size != s.items[i].size()) {
        return f.fail("items", at + " must be an array of 7 numbers");
      }
      for (std::uint32_t k = 0; k < e.via.array.size; ++k) {
        if (!Fields::to_double(e.via.array.ptr[k], s.items[i][k])) {
          return f.fail("items", at + "[" + std::to_string(k) + "] must be a number");
        }
      }
    }
    s.num_items = items->via.array.size;
  }
  const object* held = f.get("held_item", false);
  if (!f.ok()) return false;
  if (held != nullptr) {
    std::int64_t v = 0;
    if (held->type == mt::POSITIVE_INTEGER && held->via.u64 < kMaxStateItems) {
      v = static_cast<std::int64_t>(held->via.u64);
    } else if (held->type == mt::NEGATIVE_INTEGER && held->via.i64 == -1) {
      v = -1;
    } else {
      return f.fail("held_item", "must be -1 or an item index");
    }
    s.held_item = static_cast<std::int32_t>(v);
  }
  return true;
}

// Decode `args` for one command. Returns false with the error in `f`.
bool decode_args(CommandType type, Fields& f, Command& out) {
  switch (type) {
    case CommandType::kMoveJ: {
      MoveJ c;
      if (!f.numbers("q", c.q.data(), kNumJoints) || !f.number("speed_scale", c.speed_scale)) {
        return false;
      }
      out = c;
      return true;
    }
    case CommandType::kMoveL: {
      MoveL c;
      Fields pose(nullptr, "");
      double wxyz[4] = {1, 0, 0, 0};
      if (!f.submap("pose", pose)) return false;
      if (!pose.numbers("position", c.pose.position.data(), 3) ||
          !pose.numbers("orientation", wxyz, 4)) {
        return f.adopt(pose);
      }
      c.pose.orientation = Eigen::Quaterniond(wxyz[0], wxyz[1], wxyz[2], wxyz[3]);
      if (!f.number("speed_scale", c.speed_scale)) return false;
      out = c;
      return true;
    }
    case CommandType::kPickPlace: {
      PickPlace c;
      if (!f.u32("box_id", c.box_id)) return false;
      out = c;
      return true;
    }
    case CommandType::kRunJob: {
      RunJob c;
      if (!f.u32_list("box_ids", c.box_ids)) return false;
      out = std::move(c);
      return true;
    }
    case CommandType::kSetPayload: {
      SetPayload c;
      if (!f.number("mass", c.mass) || !f.numbers("com", c.com.data(), 3)) return false;
      out = c;
      return true;
    }
    case CommandType::kStop:
      out = Stop{};
      return true;
    case CommandType::kEStop:
      out = EStop{};
      return true;
    case CommandType::kReset:
      out = Reset{};
      return true;
    case CommandType::kGetState:
      out = GetState{};
      return true;
    case CommandType::kPing:
      out = Ping{};
      return true;
  }
  return f.fail("cmd", "is not handled");  // unreachable for valid CommandType values
}

}  // namespace

// ------------------------------------------------------------------------------------------
// Encoders
// ------------------------------------------------------------------------------------------
void encode_request(const Request& req, Bytes& out) {
  out.clear();
  ByteWriter w{&out};
  Packer pk(w);
  pk.pack_map(4);
  pack_str(pk, "schema_version");
  pk.pack_uint32(req.schema_version);
  pack_str(pk, "id");
  pk.pack_uint64(req.id);
  pack_str(pk, "cmd");
  pack_str(pk, command_name(command_type(req.command)));
  pack_str(pk, "args");
  std::visit(ArgsPacker{pk}, req.command);
}

void encode_reply(const Reply& reply, Bytes& out) {
  out.clear();
  ByteWriter w{&out};
  Packer pk(w);
  pk.pack_map(5);
  pack_str(pk, "schema_version");
  pk.pack_uint32(reply.schema_version);
  pack_str(pk, "id");
  if (reply.id) {
    pk.pack_uint64(*reply.id);
  } else {
    pk.pack_nil();
  }
  pack_str(pk, "code");
  pk.pack_uint8(static_cast<std::uint8_t>(reply.code));
  pack_str(pk, "message");
  pack_str(pk, reply.message);
  pack_str(pk, "result");
  std::visit(ResultPacker{pk}, reply.result);
}

void encode_state(const RobotStateSnapshot& state, Bytes& out) {
  out.clear();
  ByteWriter w{&out};
  Packer pk(w);
  pk.pack_map(3);
  pack_str(pk, "schema_version");
  pk.pack_uint32(kSchemaVersion);
  pack_str(pk, "type");
  pack_str(pk, "state");
  pack_str(pk, "state");
  pack_state_map(pk, state);
}

Bytes encode_request(const Request& req) {
  Bytes b;
  encode_request(req, b);
  return b;
}
Bytes encode_reply(const Reply& reply) {
  Bytes b;
  encode_reply(reply, b);
  return b;
}
Bytes encode_state(const RobotStateSnapshot& state) {
  Bytes b;
  encode_state(state, b);
  return b;
}

// ------------------------------------------------------------------------------------------
// Decoders
// ------------------------------------------------------------------------------------------
Decoded<Request> decode_request(ByteView bytes) noexcept {
  using R = Decoded<Request>;
  try {
    msgpack::object_handle oh;
    if (auto err = unpack_one(bytes, oh); !err.empty()) return R::fail(ErrorCode::kMalformed, err);
    const object& root = oh.get();
    if (root.type != mt::MAP) {
      return R::fail(ErrorCode::kMalformed,
                     std::string("request must be a msgpack map, got ") + type_name(root));
    }
    Fields top(&root, "request");
    Request req;

    // id first, so that every later error can still be correlated by the client.
    if (!top.u64("id", req.id)) return R::fail(ErrorCode::kMalformed, top.error());

    const object* ver = top.get("schema_version", false);
    if (!top.ok()) return R::fail(ErrorCode::kMalformed, top.error(), req.id);
    if (ver == nullptr) {
      return R::fail(ErrorCode::kBadSchemaVersion, "request.schema_version is required", req.id);
    }
    if (ver->type != mt::POSITIVE_INTEGER || ver->via.u64 < kMinSchemaVersion ||
        ver->via.u64 > kSchemaVersion) {
      const std::string got = ver->type == mt::POSITIVE_INTEGER ? std::to_string(ver->via.u64)
                                                                : std::string(type_name(*ver));
      return R::fail(ErrorCode::kBadSchemaVersion,
                     "schema_version " + got + " is not supported (server supports " +
                         std::to_string(kMinSchemaVersion) + ".." + std::to_string(kSchemaVersion) +
                         ")",
                     req.id);
    }
    req.schema_version = static_cast<std::uint32_t>(ver->via.u64);

    const object* cmd = top.get("cmd", true);
    if (cmd == nullptr) return R::fail(ErrorCode::kMalformed, top.error(), req.id);
    if (cmd->type != mt::STR) {
      return R::fail(ErrorCode::kMalformed,
                     std::string("request.cmd must be a string, got ") + type_name(*cmd), req.id);
    }
    const std::string_view name(cmd->via.str.ptr, cmd->via.str.size);
    const auto type = command_from_name(name);
    if (!type) {
      return R::fail(ErrorCode::kUnknownCommand, "unknown command '" + printable(name) + "'",
                     req.id);
    }

    const object* args = top.get("args", false);
    if (!top.ok()) return R::fail(ErrorCode::kMalformed, top.error(), req.id);
    if (args != nullptr && args->type != mt::MAP && args->type != mt::NIL) {
      return R::fail(ErrorCode::kInvalidArgument,
                     std::string("request.args must be a map, got ") + type_name(*args), req.id);
    }
    Fields fa(args != nullptr && args->type == mt::MAP ? args : nullptr, "args");
    if (!decode_args(*type, fa, req.command)) {
      return R::fail(ErrorCode::kInvalidArgument, fa.error(), req.id);
    }
    return R::ok(std::move(req));
  } catch (const std::exception& e) {
    return R::fail(ErrorCode::kMalformed, std::string("decode failed: ") + e.what());
  } catch (...) {
    return R::fail(ErrorCode::kMalformed, "decode failed");
  }
}

Decoded<Reply> decode_reply(ByteView bytes) noexcept {
  using R = Decoded<Reply>;
  try {
    msgpack::object_handle oh;
    if (auto err = unpack_one(bytes, oh); !err.empty()) return R::fail(ErrorCode::kMalformed, err);
    const object& root = oh.get();
    if (root.type != mt::MAP) return R::fail(ErrorCode::kMalformed, "reply must be a map");
    Fields top(&root, "reply");
    Reply r;
    std::uint64_t code = 0;
    if (!top.u32("schema_version", r.schema_version) || !top.u64("code", code)) {
      return R::fail(ErrorCode::kMalformed, top.error());
    }
    const object* id = top.get("id", false);
    if (id != nullptr && id->type == mt::POSITIVE_INTEGER) {
      r.id = id->via.u64;
    } else if (id != nullptr && id->type != mt::NIL) {
      return R::fail(ErrorCode::kMalformed, "reply.id must be uint or nil");
    }
    const object* msg = top.get("message", false);
    if (msg != nullptr) {
      if (msg->type != mt::STR) return R::fail(ErrorCode::kMalformed, "reply.message must be str");
      r.message.assign(msg->via.str.ptr, msg->via.str.size);
    }
    if (!top.ok()) return R::fail(ErrorCode::kMalformed, top.error());
    if (auto c = error_code_from_int(code)) {
      r.code = *c;
    } else {
      // A newer server may add codes (additive change). Surface them instead of failing.
      r.code = ErrorCode::kInternal;
      r.message = "unknown error code " + std::to_string(code) + ": " + r.message;
    }

    const object* result = top.get("result", false);
    if (!top.ok()) return R::fail(ErrorCode::kMalformed, top.error());
    if (result != nullptr && result->type == mt::MAP && r.code == ErrorCode::kOk) {
      Fields fr(result, "reply.result");
      if (fr.get("job_id", false) != nullptr) {
        JobAccepted j;
        if (!fr.u64("job_id", j.job_id)) return R::fail(ErrorCode::kMalformed, fr.error());
        r.result = j;
      } else if (fr.get("server_time_ns", false) != nullptr) {
        Pong p;
        if (!fr.u64("server_time_ns", p.server_time_ns)) {
          return R::fail(ErrorCode::kMalformed, fr.error());
        }
        r.result = p;
      } else if (fr.get("state", false) != nullptr) {
        Fields fs(nullptr, "");
        RobotStateSnapshot s;
        if (!fr.submap("state", fs) || !decode_state_map(fs, s)) {
          return R::fail(ErrorCode::kMalformed, fr.ok() ? fs.error() : fr.error());
        }
        r.result = s;
      }
      if (!fr.ok()) return R::fail(ErrorCode::kMalformed, fr.error());
    } else if (result != nullptr && result->type != mt::MAP && result->type != mt::NIL) {
      return R::fail(ErrorCode::kMalformed, "reply.result must be a map");
    }
    return R::ok(std::move(r));
  } catch (const std::exception& e) {
    return R::fail(ErrorCode::kMalformed, std::string("decode failed: ") + e.what());
  } catch (...) {
    return R::fail(ErrorCode::kMalformed, "decode failed");
  }
}

Decoded<RobotStateSnapshot> decode_state(ByteView bytes) noexcept {
  using R = Decoded<RobotStateSnapshot>;
  try {
    msgpack::object_handle oh;
    if (auto err = unpack_one(bytes, oh); !err.empty()) return R::fail(ErrorCode::kMalformed, err);
    const object& root = oh.get();
    if (root.type != mt::MAP) return R::fail(ErrorCode::kMalformed, "state must be a map");
    Fields top(&root, "msg");
    std::uint32_t version = 0;
    if (!top.u32("schema_version", version)) return R::fail(ErrorCode::kMalformed, top.error());
    if (version < kMinSchemaVersion || version > kSchemaVersion) {
      return R::fail(ErrorCode::kBadSchemaVersion,
                     "state schema_version " + std::to_string(version) + " not supported");
    }
    const object* type = top.get("type", true);
    if (type == nullptr || !is_key(*type, "state")) {
      return R::fail(ErrorCode::kMalformed, top.ok() ? "msg.type must be \"state\"" : top.error());
    }
    Fields fs(nullptr, "");
    RobotStateSnapshot s;
    if (!top.submap("state", fs)) return R::fail(ErrorCode::kMalformed, top.error());
    if (!decode_state_map(fs, s)) return R::fail(ErrorCode::kMalformed, fs.error());
    return R::ok(s);
  } catch (const std::exception& e) {
    return R::fail(ErrorCode::kMalformed, std::string("decode failed: ") + e.what());
  } catch (...) {
    return R::fail(ErrorCode::kMalformed, "decode failed");
  }
}

std::uint64_t fnv1a64(ByteView bytes) noexcept {
  std::uint64_t h = 0xcbf29ce484222325ULL;
  for (const std::uint8_t b : bytes) {
    h ^= b;
    h *= 0x100000001b3ULL;
  }
  return h;
}

}  // namespace rcs::api
