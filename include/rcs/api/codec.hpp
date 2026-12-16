// msgpack encoding and decoding of the API messages (wire format: docs/protocol.md).
//
// Decoding is the attack surface: it takes untrusted bytes from the network. The decoders
// never throw and never abort; every failure becomes a DecodeError carrying the ErrorCode to
// send back. They are fuzzed by tests/api/fuzz/fuzz_decode.cpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "rcs/api/protocol.hpp"

namespace rcs::api {

using Bytes = std::vector<std::uint8_t>;
using ByteView = std::span<const std::uint8_t>;

// Hard limits applied while parsing, before any object is materialised, so a hostile message
// cannot make the server allocate much. ZMQ_MAXMSGSIZE on the ROUTER enforces kMaxMessageBytes
// at the transport level too.
struct DecodeLimits {
  static constexpr std::size_t kMaxMessageBytes = 64 * 1024;
  static constexpr std::size_t kMaxArrayLength = 256;
  static constexpr std::size_t kMaxMapEntries = 64;
  static constexpr std::size_t kMaxStringBytes = 1024;
  static constexpr std::size_t kMaxBinBytes = 1024;
  static constexpr std::size_t kMaxExtBytes = 1024;
  static constexpr std::size_t kMaxDepth = 8;
};

struct DecodeError {
  ErrorCode code = ErrorCode::kMalformed;
  std::string message;
  std::optional<std::uint64_t> id;  // request id, if it could be read before the error
};

template <class T>
struct Decoded {
  std::optional<T> value;  // set on success
  DecodeError error;       // meaningful only when !value

  explicit operator bool() const noexcept { return value.has_value(); }
  static Decoded ok(T v) { return {std::move(v), {}}; }
  static Decoded fail(ErrorCode code, std::string msg, std::optional<std::uint64_t> id = {}) {
    return {std::nullopt, DecodeError{code, std::move(msg), id}};
  }
};

// Encoders append nothing: they clear `out` and write one complete message (capacity is reused,
// so steady-state encoding does not allocate).
void encode_request(const Request& req, Bytes& out);
void encode_reply(const Reply& reply, Bytes& out);
void encode_state(const RobotStateSnapshot& state, Bytes& out);  // one PUB message

Bytes encode_request(const Request& req);
Bytes encode_reply(const Reply& reply);
Bytes encode_state(const RobotStateSnapshot& state);

// Structural decoding: msgpack syntax, types, required fields, schema version, command name.
// Semantic checks (finite numbers, joint limits, ranges) are validate() in validation.hpp.
Decoded<Request> decode_request(ByteView bytes) noexcept;
Decoded<Reply> decode_reply(ByteView bytes) noexcept;
Decoded<RobotStateSnapshot> decode_state(ByteView bytes) noexcept;

// 64-bit FNV-1a of the raw request bytes; the idempotency cache stores it to detect a request id
// that is reused for a different request.
std::uint64_t fnv1a64(ByteView bytes) noexcept;

inline ByteView as_bytes(const std::string& s) noexcept {
  return {reinterpret_cast<const std::uint8_t*>(s.data()), s.size()};
}

}  // namespace rcs::api
