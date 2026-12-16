// libFuzzer target for rcs_bridge's inbound path (build with the `fuzz` preset):
// bytes from a viewer's TCP connection -> HTTP upgrade -> WebSocket frames -> messages -> JSON ->
// commands -> Translator.
//
// Input layout: byte 0 picks the read size (1..64 bytes per feed, so frames arrive split at
// every possible point, as from a socket); the rest is the byte stream. As in ViewerConnection,
// the stream goes to the handshake parser first, and whatever follows an accepted request head
// goes to the frame decoder; if the handshake is not accepted, the whole stream goes to the
// decoder (which then fails on the HTTP text or parses frames).
//
// Properties checked on every input (a violation calls __builtin_trap(), a crash to libFuzzer):
//   1. The handshake parser and the decoder never crash; a refused handshake has an HTTP error
//      status and a response.
//   2. Every text message is valid UTF-8, every message fits the size limit, control payloads
//      are at most 125 bytes, a close code is valid (or 1005 for none), an error carries 1002,
//      1007 or 1009, and nothing comes after a close or an error.
//   3. A message re-encoded as a masked client frame decodes to the same message.
//   4. JSON that parses writes back to text that parses to the same value.
//   5. The Translator answers every text and binary message exactly once (after the
//      controller has replied OK to every request it sent).
//
// The same function runs in the unit tests over tests/bridge/fuzz/seeds (test_fuzz_seeds.cpp).
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "rcs/api/codec.hpp"
#include "rcs/bridge/json.hpp"
#include "rcs/bridge/translator.hpp"
#include "rcs/bridge/utf8.hpp"
#include "rcs/bridge/ws_frame.hpp"
#include "rcs/bridge/ws_handshake.hpp"
#include "rcs/obs/metrics.hpp"

namespace {

using namespace rcs::bridge;

void check(bool ok) {
  if (!ok) __builtin_trap();
}

constexpr std::size_t kLimit = 4096;

class CountingSink final : public TranslatorSink {
 public:
  void send(ViewerId, std::string_view, MessageClass) override { ++answers; }
  void broadcast(std::string_view, MessageClass) override {}
  bool send_request(Channel channel, rcs::api::ByteView bytes) override {
    requests.push_back({channel, rcs::api::Bytes(bytes.begin(), bytes.end())});
    return true;
  }
  std::size_t answers = 0;
  std::vector<std::pair<Channel, rcs::api::Bytes>> requests;
};

void check_json(std::string_view text) {
  const auto v = json::parse(text);
  if (!v) return;
  const std::string once = json::write(*v);
  const auto again = json::parse(once);
  check(again.has_value());
  check(json::write(*again) == once);
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  if (size == 0) return 0;
  const std::size_t chunk = (data[0] % 64U) + 1U;
  const std::string_view stream(reinterpret_cast<const char*>(data + 1), size - 1);

  // 1. Handshake.
  ws::HandshakeConfig hs;
  hs.max_header_bytes = 1024;
  const ws::HandshakeResult r = ws::process_handshake(stream, hs);
  std::string_view frames = stream;
  if (r.kind == ws::HandshakeResult::Kind::kAccept) {
    check(r.status == 101 && r.consumed <= stream.size());
    frames = stream.substr(r.consumed);
  } else if (r.kind == ws::HandshakeResult::Kind::kReject) {
    check(r.status >= 400 && !r.response.empty());
  }

  // 2. Frames, fed in pieces.
  ws::Decoder dec(ws::Decoder::Role::kServer, ws::Decoder::Limits{kLimit});
  std::vector<Incoming> messages;
  bool ended = false;
  for (std::size_t pos = 0; pos < frames.size() || !ended;) {
    if (pos < frames.size()) {
      const std::size_t n = std::min(chunk, frames.size() - pos);
      dec.feed(frames.substr(pos, n));
      pos += n;
    }
    bool any = false;
    while (auto ev = dec.next()) {
      any = true;
      check(!ended);
      using K = ws::Event::Kind;
      switch (ev->kind) {
        case K::kText:
          check(valid_utf8(ev->payload));
          [[fallthrough]];
        case K::kBinary: {
          check(ev->payload.size() <= kLimit);
          // 3. Masked re-encoding round trip.
          std::string again;
          const ws::Mask mask{0x12, 0x34, 0x56, 0x78};
          ws::encode_frame(ev->kind == K::kText ? ws::Opcode::kText : ws::Opcode::kBinary,
                           ev->payload, again, &mask);
          ws::Decoder d2(ws::Decoder::Role::kServer, ws::Decoder::Limits{kLimit});
          d2.feed(again);
          const auto back = d2.next();
          check(back && back->kind == ev->kind && back->payload == ev->payload);
          if (ev->kind == K::kText) check_json(ev->payload);
          messages.push_back(Incoming{1, std::move(ev->payload), ev->kind == K::kBinary, {}});
          break;
        }
        case K::kPing:
        case K::kPong:
          check(ev->payload.size() <= ws::kMaxControlPayload);
          break;
        case K::kClose:
          check(ev->code == ws::close_code::kNoStatus || ws::valid_close_code(ev->code));
          check(valid_utf8(ev->payload));
          ended = true;
          break;
        case K::kError:
          check(ev->code == ws::close_code::kProtocolError ||
                ev->code == ws::close_code::kInvalidPayload ||
                ev->code == ws::close_code::kMessageTooBig);
          ended = true;
          break;
      }
    }
    if (pos >= frames.size() && !any) break;
  }
  if (ended) check(!dec.next().has_value());

  // 5. Every message gets exactly one answer.
  if (!messages.empty()) {
    rcs::obs::MetricsRegistry registry;
    BridgeMetrics metrics(registry);
    CountingSink sink;
    TranslatorConfig cfg;
    cfg.hello.items = {"box_00", "box_01", "box_11"};
    Translator tr(cfg, sink, metrics);
    const Clock::time_point t0{std::chrono::seconds(100)};
    rcs::api::RobotStateSnapshot s;
    s.sequence = 1;
    s.timestamp_ns = 1'000'000'000;
    s.mode = static_cast<rcs::api::RobotMode>(data[0] % rcs::api::kNumRobotModes);
    tr.on_state(s, t0);
    tr.on_viewer_messages(messages, t0);
    for (const auto& [channel, bytes] : sink.requests) {
      const auto req = rcs::api::decode_request(bytes);
      check(static_cast<bool>(req));
      rcs::api::Reply rep;
      rep.id = req.value->id;
      if (std::holds_alternative<rcs::api::PickPlace>(req.value->command)) {
        rep.result = rcs::api::JobAccepted{7};
      }
      tr.on_reply(channel, rcs::api::encode_reply(rep), t0);
    }
    check(sink.answers == messages.size());
    check(tr.inflight() == 0);
  }
  return 0;
}
