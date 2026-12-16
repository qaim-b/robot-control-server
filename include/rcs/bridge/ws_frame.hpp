// WebSocket framing (RFC 6455 section 5), written for rcs_bridge: no extensions, no
// subprotocols.
//
// The Decoder is the attack surface: it takes untrusted bytes from the network. It never throws
// on input and never aborts. Every protocol violation becomes an Event::kError that carries the
// close code the endpoint must send (RFC 6455 section 7.4.1). It is fuzzed by
// tests/bridge/fuzz/fuzz_ws.cpp.
//
// What it enforces, in the server role:
//   - every client frame is masked (5.1), RSV1-3 are zero (5.2: no extension was negotiated),
//     the opcode is one of the six defined ones (5.2);
//   - control frames (close, ping, pong) are not fragmented and carry at most 125 bytes (5.5);
//   - the payload length uses the minimal encoding, and the 64-bit form has its top bit clear
//     (5.2);
//   - fragmentation (5.4): a continuation frame needs an open message, a new text/binary frame
//     must not start inside one; control frames may arrive between fragments;
//   - a text message is valid UTF-8 once complete (8.1), otherwise 1007;
//   - a message (all fragments together) is at most Limits::max_message_bytes, otherwise 1009.
//     This is checked against the frame header, before the payload is buffered;
//   - a close frame has no payload, or a valid status code (7.4) and a UTF-8 reason. A 1-byte
//     payload is a protocol error.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace rcs::bridge::ws {

enum class Opcode : std::uint8_t {
  kContinuation = 0x0,
  kText = 0x1,
  kBinary = 0x2,
  kClose = 0x8,
  kPing = 0x9,
  kPong = 0xA,
};

// Close status codes (RFC 6455 section 7.4.1).
namespace close_code {
inline constexpr std::uint16_t kNormal = 1000;
inline constexpr std::uint16_t kGoingAway = 1001;
inline constexpr std::uint16_t kProtocolError = 1002;
inline constexpr std::uint16_t kUnsupportedData = 1003;
inline constexpr std::uint16_t kNoStatus = 1005;  // reported locally, never sent
inline constexpr std::uint16_t kInvalidPayload = 1007;
inline constexpr std::uint16_t kPolicyViolation = 1008;
inline constexpr std::uint16_t kMessageTooBig = 1009;
inline constexpr std::uint16_t kInternalError = 1011;
}  // namespace close_code

// True if `code` may appear in a close frame on the wire: 1000-1003, 1007-1011 and 3000-4999.
// 1004-1006 and 1015 are reserved; 1012-1014 and the rest of 1000-2999 are not accepted either
// (the same set as the Autobahn test suite).
bool valid_close_code(std::uint16_t code) noexcept;

inline constexpr std::size_t kMaxControlPayload = 125;
inline constexpr std::size_t kMaxFrameHeader = 14;  // 2 + 8 (length) + 4 (mask)

using Mask = std::array<std::uint8_t, 4>;

// Appends one frame to `out`. `mask` = nullptr writes an unmasked frame (server to client);
// a mask is needed for client frames (tests and the fuzz target use it). `fin` = false writes a
// fragment of a longer message.
void encode_frame(Opcode op, std::string_view payload, std::string& out, const Mask* mask = nullptr,
                  bool fin = true);
// Payload of a close frame: the code (big-endian) and a reason. The reason is cut to fit the
// 125-byte control frame limit (at a UTF-8 boundary).
std::string close_payload(std::uint16_t code, std::string_view reason);

struct Event {
  enum class Kind : std::uint8_t {
    kText,    // a complete text message (valid UTF-8)
    kBinary,  // a complete binary message
    kPing,    // payload = ping data; the endpoint answers with a pong carrying the same data
    kPong,
    kClose,  // the peer's close frame: code (kNoStatus if it had no payload), payload = reason
    kError,  // protocol violation: code = the close code to send, payload = why (for logs)
  };
  Kind kind = Kind::kText;
  std::string payload;
  std::uint16_t code = 0;
};

class Decoder {
 public:
  enum class Role : std::uint8_t {
    kServer,  // decodes client frames: they must be masked
    kClient,  // decodes server frames: they must not be masked
  };
  struct Limits {
    std::size_t max_message_bytes = 64 * 1024;
  };

  explicit Decoder(Role role) : Decoder(role, Limits{}) {}
  Decoder(Role role, Limits limits) : role_(role), limits_(limits) {}

  // Appends bytes received from the socket. Bytes fed after a kClose or kError event are
  // ignored.
  void feed(std::span<const std::uint8_t> bytes);
  void feed(std::string_view bytes) {
    feed(std::span(reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size()));
  }

  // The next complete event, or nullopt if more bytes are needed. After a kClose or kError
  // event the decoder is finished and returns nullopt forever.
  std::optional<Event> next();

  bool finished() const noexcept { return finished_; }
  // Bytes received but not yet consumed (at most one frame's worth plus one socket read).
  std::size_t buffered() const noexcept { return buf_.size() - pos_; }

 private:
  Event fail(std::uint16_t code, std::string why);

  Role role_;
  Limits limits_;
  std::string buf_;
  std::size_t pos_ = 0;  // first unconsumed byte of buf_
  bool finished_ = false;
  // Fragmented message being assembled.
  bool in_message_ = false;
  Opcode message_op_ = Opcode::kText;
  std::string message_;
};

}  // namespace rcs::bridge::ws
