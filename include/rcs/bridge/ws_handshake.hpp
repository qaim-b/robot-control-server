// The WebSocket opening handshake (RFC 6455 section 4.2), server side.
//
// process_handshake() looks at the bytes a new TCP connection has sent so far. It waits until
// the HTTP request head is complete (CRLF CRLF), then either accepts the upgrade (101 Switching
// Protocols with Sec-WebSocket-Accept) or refuses it with an HTTP error and the reason:
//   400 bad request line, header syntax, missing Host, missing or bad Sec-WebSocket-Key,
//       Connection without the "upgrade" token
//   403 Origin not allowed (see OriginPolicy)
//   405 not GET
//   426 no "Upgrade: websocket" (a plain HTTP request), or Sec-WebSocket-Version is not 13
//   431 the request head is longer than max_header_bytes
//   505 not HTTP/1.1 or later
// No extension and no subprotocol is ever selected, so the 101 response carries neither header.
// Like the frame decoder, this parses untrusted bytes: it never throws on input.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace rcs::bridge::ws {

std::string base64_encode(std::span<const std::uint8_t> bytes);
// Strict RFC 4648 decoding: standard alphabet, '=' padding required, no whitespace.
std::optional<std::vector<std::uint8_t>> base64_decode(std::string_view text);
// 20-byte SHA-1 digest (OpenSSL libcrypto).
std::vector<std::uint8_t> sha1(std::string_view data);
// Sec-WebSocket-Accept for a Sec-WebSocket-Key: base64(SHA-1(key + RFC 6455 GUID)).
std::string accept_key(std::string_view client_key);

// Which browser pages may open a connection. A browser always sends Origin; other clients
// (Python, curl) usually do not, and a request without Origin is accepted.
struct OriginPolicy {
  bool allow_any = false;  // accept every Origin
  // Accept pages served from this machine: Origin host "localhost", "127.0.0.1" or "[::1]",
  // any scheme and port (the viewer's dev server is http://localhost:5173).
  bool allow_loopback = true;
  std::vector<std::string> allowed;  // exact origins, e.g. "https://example.github.io"
};
bool origin_allowed(std::string_view origin, const OriginPolicy& policy);

struct HandshakeConfig {
  std::size_t max_header_bytes = 8 * 1024;
  OriginPolicy origins;
};

struct HandshakeResult {
  enum class Kind : std::uint8_t {
    kIncomplete,  // need more bytes
    kAccept,      // send `response` (101), then speak WebSocket
    kReject,      // send `response` (an HTTP error), then close
  };
  Kind kind = Kind::kIncomplete;
  int status = 0;            // HTTP status sent
  std::size_t consumed = 0;  // length of the request head; bytes after it are WebSocket data
  std::string response;      // complete HTTP response
  std::string reason;        // why it was refused (for logs and metrics)
  std::string target;        // request target, e.g. "/"
  std::string origin;        // Origin header, empty if absent
};

HandshakeResult process_handshake(std::string_view received, const HandshakeConfig& config);

}  // namespace rcs::bridge::ws
