#include "rcs/bridge/ws_handshake.hpp"

#include <openssl/evp.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <stdexcept>
#include <utility>

namespace rcs::bridge::ws {

namespace {

constexpr std::string_view kGuid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";  // RFC 6455 1.3
constexpr char kAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

int b64_value(char c) noexcept {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

char lower(char c) noexcept {
  return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

bool iequals(std::string_view a, std::string_view b) noexcept {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (lower(a[i]) != lower(b[i])) return false;
  }
  return true;
}

std::string_view trim(std::string_view s) noexcept {
  while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) s.remove_prefix(1);
  while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) s.remove_suffix(1);
  return s;
}

// True if the comma-separated header value contains `token` (case-insensitive).
bool has_token(std::string_view value, std::string_view token) noexcept {
  while (!value.empty()) {
    const std::size_t comma = value.find(',');
    if (iequals(trim(value.substr(0, comma)), token)) return true;
    if (comma == std::string_view::npos) break;
    value.remove_prefix(comma + 1);
  }
  return false;
}

// RFC 7230 token characters (header field names).
bool tchar(char c) noexcept {
  if (std::isalnum(static_cast<unsigned char>(c)) != 0) return true;
  return std::string_view("!#$%&'*+-.^_`|~").find(c) != std::string_view::npos;
}

const char* status_text(int status) noexcept {
  switch (status) {
    case 101:
      return "Switching Protocols";
    case 400:
      return "Bad Request";
    case 403:
      return "Forbidden";
    case 405:
      return "Method Not Allowed";
    case 426:
      return "Upgrade Required";
    case 431:
      return "Request Header Fields Too Large";
    case 505:
      return "HTTP Version Not Supported";
    default:
      return "Error";
  }
}

HandshakeResult reject(int status, std::string reason, std::size_t consumed,
                       std::string_view extra_headers = {}) {
  HandshakeResult r;
  r.kind = HandshakeResult::Kind::kReject;
  r.status = status;
  r.consumed = consumed;
  const std::string body = "rcs_bridge: " + reason + "\n";
  r.response = "HTTP/1.1 " + std::to_string(status) + " " + status_text(status) +
               "\r\nContent-Type: text/plain; charset=utf-8\r\nContent-Length: " +
               std::to_string(body.size()) + "\r\nConnection: close\r\n";
  r.response.append(extra_headers);
  r.response += "\r\n" + body;
  r.reason = std::move(reason);
  return r;
}

}  // namespace

std::string base64_encode(std::span<const std::uint8_t> bytes) {
  std::string out;
  out.reserve((bytes.size() + 2) / 3 * 4);
  std::size_t i = 0;
  for (; i + 3 <= bytes.size(); i += 3) {
    const std::uint32_t v = (std::uint32_t{bytes[i]} << 16) | (std::uint32_t{bytes[i + 1]} << 8) |
                            std::uint32_t{bytes[i + 2]};
    out.push_back(kAlphabet[(v >> 18) & 63U]);
    out.push_back(kAlphabet[(v >> 12) & 63U]);
    out.push_back(kAlphabet[(v >> 6) & 63U]);
    out.push_back(kAlphabet[v & 63U]);
  }
  const std::size_t rest = bytes.size() - i;
  if (rest > 0) {
    std::uint32_t v = std::uint32_t{bytes[i]} << 16;
    if (rest == 2) v |= std::uint32_t{bytes[i + 1]} << 8;
    out.push_back(kAlphabet[(v >> 18) & 63U]);
    out.push_back(kAlphabet[(v >> 12) & 63U]);
    out.push_back(rest == 2 ? kAlphabet[(v >> 6) & 63U] : '=');
    out.push_back('=');
  }
  return out;
}

std::optional<std::vector<std::uint8_t>> base64_decode(std::string_view text) {
  if (text.size() % 4 != 0) return std::nullopt;
  std::vector<std::uint8_t> out;
  out.reserve(text.size() / 4 * 3);
  for (std::size_t i = 0; i < text.size(); i += 4) {
    const bool last = i + 4 == text.size();
    int v[4];
    int pad = 0;
    for (int k = 0; k < 4; ++k) {
      const char c = text[i + static_cast<std::size_t>(k)];
      if (c == '=' && last && k >= 2) {
        ++pad;
        v[k] = 0;
        continue;
      }
      if (pad > 0) return std::nullopt;  // data after padding
      v[k] = b64_value(c);
      if (v[k] < 0) return std::nullopt;
    }
    const auto u = static_cast<std::uint32_t>((v[0] << 18) | (v[1] << 12) | (v[2] << 6) | v[3]);
    out.push_back(static_cast<std::uint8_t>((u >> 16) & 0xFFU));
    if (pad < 2) out.push_back(static_cast<std::uint8_t>((u >> 8) & 0xFFU));
    if (pad < 1) out.push_back(static_cast<std::uint8_t>(u & 0xFFU));
    // Canonical encoding only: the bits dropped by the padding must be zero.
    if ((pad == 2 && (u & 0xFFFFU) != 0) || (pad == 1 && (u & 0xFFU) != 0)) return std::nullopt;
  }
  return out;
}

std::vector<std::uint8_t> sha1(std::string_view data) {
  std::array<unsigned char, EVP_MAX_MD_SIZE> md{};
  unsigned int len = 0;
  if (EVP_Digest(data.data(), data.size(), md.data(), &len, EVP_sha1(), nullptr) != 1 ||
      len != 20) {
    throw std::runtime_error("OpenSSL EVP_Digest(SHA-1) failed");
  }
  return {md.begin(), md.begin() + len};
}

std::string accept_key(std::string_view client_key) {
  std::string s(client_key);
  s.append(kGuid);
  return base64_encode(sha1(s));
}

bool origin_allowed(std::string_view origin, const OriginPolicy& policy) {
  if (policy.allow_any) return true;
  for (const auto& o : policy.allowed) {
    if (iequals(o, origin)) return true;
  }
  if (!policy.allow_loopback) return false;
  // scheme "://" host [":" port], nothing after (browsers never send a path in Origin).
  const std::size_t sep = origin.find("://");
  if (sep == std::string_view::npos) return false;
  const std::string_view scheme = origin.substr(0, sep);
  if (!iequals(scheme, "http") && !iequals(scheme, "https")) return false;
  std::string_view rest = origin.substr(sep + 3);
  std::string_view host;
  if (!rest.empty() && rest.front() == '[') {
    const std::size_t close = rest.find(']');
    if (close == std::string_view::npos) return false;
    host = rest.substr(0, close + 1);
    rest.remove_prefix(close + 1);
  } else {
    const std::size_t colon = rest.find(':');
    host = rest.substr(0, colon);
    rest.remove_prefix(colon == std::string_view::npos ? rest.size() : colon);
  }
  if (!rest.empty()) {  // ":port", digits only
    if (rest.front() != ':' || rest.size() == 1) return false;
    for (char c : rest.substr(1)) {
      if (c < '0' || c > '9') return false;
    }
  }
  return iequals(host, "localhost") || host == "127.0.0.1" || host == "[::1]";
}

HandshakeResult process_handshake(std::string_view received, const HandshakeConfig& config) {
  const std::size_t end = received.find("\r\n\r\n");
  if (end == std::string_view::npos) {
    if (received.size() > config.max_header_bytes) {
      return reject(431, "request head over " + std::to_string(config.max_header_bytes) + " bytes",
                    received.size());
    }
    return {};
  }
  const std::size_t consumed = end + 4;
  if (consumed > config.max_header_bytes) {
    return reject(431, "request head over " + std::to_string(config.max_header_bytes) + " bytes",
                  consumed);
  }
  std::string_view head = received.substr(0, end + 2);  // every line ends with CRLF

  // Request line: method SP target SP version.
  const std::size_t eol = head.find("\r\n");
  const std::string_view line = head.substr(0, eol);
  head.remove_prefix(eol + 2);
  const std::size_t sp1 = line.find(' ');
  const std::size_t sp2 = sp1 == std::string_view::npos ? sp1 : line.find(' ', sp1 + 1);
  if (sp2 == std::string_view::npos || line.find(' ', sp2 + 1) != std::string_view::npos ||
      sp1 == 0 || sp2 == sp1 + 1) {
    return reject(400, "malformed request line", consumed);
  }
  const std::string_view method = line.substr(0, sp1);
  const std::string_view target = line.substr(sp1 + 1, sp2 - sp1 - 1);
  const std::string_view version = line.substr(sp2 + 1);
  if (version.size() != 8 || version.substr(0, 5) != "HTTP/" || version[6] != '.' ||
      version[5] < '0' || version[5] > '9' || version[7] < '0' || version[7] > '9') {
    return reject(400, "malformed HTTP version", consumed);
  }
  if (version[5] != '1' || version[7] == '0') {
    return reject(505, "WebSocket needs HTTP/1.1", consumed);
  }

  // Header fields. Repeated fields that matter here are refused rather than merged.
  std::string_view upgrade, connection, key, ws_version, origin;
  int host_n = 0, key_n = 0, version_n = 0, origin_n = 0;
  std::string upgrade_all, connection_all;
  while (!head.empty()) {
    const std::size_t e = head.find("\r\n");
    const std::string_view field = head.substr(0, e);
    head.remove_prefix(e + 2);
    if (field.empty() || field.front() == ' ' || field.front() == '\t') {
      return reject(400, "obsolete header line folding", consumed);
    }
    const std::size_t colon = field.find(':');
    if (colon == std::string_view::npos || colon == 0) {
      return reject(400, "malformed header field", consumed);
    }
    const std::string_view name = field.substr(0, colon);
    if (!std::all_of(name.begin(), name.end(), tchar)) {
      return reject(400, "malformed header name", consumed);
    }
    const std::string_view value = trim(field.substr(colon + 1));
    for (char c : value) {
      const auto u = static_cast<unsigned char>(c);
      if ((u < 0x20 && c != '\t') || u == 0x7F) {
        return reject(400, "control character in a header value", consumed);
      }
    }
    if (iequals(name, "host")) {
      ++host_n;
    } else if (iequals(name, "upgrade")) {
      upgrade_all.append(value).push_back(',');
    } else if (iequals(name, "connection")) {
      connection_all.append(value).push_back(',');
    } else if (iequals(name, "sec-websocket-key")) {
      key = value;
      ++key_n;
    } else if (iequals(name, "sec-websocket-version")) {
      ws_version = value;
      ++version_n;
    } else if (iequals(name, "origin")) {
      origin = value;
      ++origin_n;
    }
  }
  upgrade = upgrade_all;
  connection = connection_all;

  HandshakeResult r;
  if (method != "GET") {
    r = reject(405, "only GET can be upgraded", consumed, "Allow: GET\r\n");
  } else if (host_n != 1) {
    r = reject(400, "missing or repeated Host header", consumed);
  } else if (!has_token(upgrade, "websocket")) {
    r = reject(426,
               "this is a WebSocket endpoint (amc-live protocol); connect with a WebSocket "
               "client",
               consumed, "Upgrade: websocket\r\nSec-WebSocket-Version: 13\r\n");
  } else if (!has_token(connection, "upgrade")) {
    r = reject(400, "Connection header lacks the upgrade token", consumed);
  } else if (version_n != 1 || ws_version != "13") {
    r = reject(426, "Sec-WebSocket-Version must be 13", consumed, "Sec-WebSocket-Version: 13\r\n");
  } else if (key_n != 1) {
    r = reject(400, "missing or repeated Sec-WebSocket-Key", consumed);
  } else if (const auto k = base64_decode(key); !k || k->size() != 16) {
    r = reject(400, "Sec-WebSocket-Key is not 16 bytes in base64", consumed);
  } else if (origin_n > 1) {
    r = reject(400, "repeated Origin header", consumed);
  } else if (origin_n == 1 && !origin_allowed(origin, config.origins)) {
    r = reject(403, "origin " + std::string(origin) + " is not allowed (see --allow-origin)",
               consumed);
  } else {
    r.kind = HandshakeResult::Kind::kAccept;
    r.status = 101;
    r.consumed = consumed;
    r.response =
        "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
        "Sec-WebSocket-Accept: " +
        accept_key(key) + "\r\n\r\n";
  }
  r.target = std::string(target);
  r.origin = std::string(origin);
  return r;
}

}  // namespace rcs::bridge::ws
