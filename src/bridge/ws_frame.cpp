#include "rcs/bridge/ws_frame.hpp"

#include <algorithm>
#include <utility>

#include "rcs/bridge/utf8.hpp"

namespace rcs::bridge::ws {

namespace {

bool is_control(std::uint8_t op) noexcept {
  return (op & 0x8U) != 0;
}

bool known_opcode(std::uint8_t op) noexcept {
  switch (op) {
    case 0x0:
    case 0x1:
    case 0x2:
    case 0x8:
    case 0x9:
    case 0xA:
      return true;
    default:
      return false;
  }
}

}  // namespace

bool valid_close_code(std::uint16_t code) noexcept {
  return (code >= 1000 && code <= 1003) || (code >= 1007 && code <= 1011) ||
         (code >= 3000 && code <= 4999);
}

void encode_frame(Opcode op, std::string_view payload, std::string& out, const Mask* mask,
                  bool fin) {
  const std::size_t n = payload.size();
  out.push_back(static_cast<char>((fin ? 0x80U : 0x00U) | static_cast<unsigned>(op)));
  const unsigned mask_bit = mask != nullptr ? 0x80U : 0x00U;
  if (n < 126) {
    out.push_back(static_cast<char>(mask_bit | static_cast<unsigned>(n)));
  } else if (n <= 0xFFFF) {
    out.push_back(static_cast<char>(mask_bit | 126U));
    out.push_back(static_cast<char>((n >> 8) & 0xFFU));
    out.push_back(static_cast<char>(n & 0xFFU));
  } else {
    out.push_back(static_cast<char>(mask_bit | 127U));
    const auto len = static_cast<std::uint64_t>(n);
    for (int shift = 56; shift >= 0; shift -= 8) {
      out.push_back(static_cast<char>((len >> shift) & 0xFFU));
    }
  }
  if (mask == nullptr) {
    out.append(payload);
    return;
  }
  for (const std::uint8_t m : *mask) out.push_back(static_cast<char>(m));
  const std::size_t start = out.size();
  out.append(payload);
  for (std::size_t i = 0; i < n; ++i) {
    out[start + i] = static_cast<char>(static_cast<std::uint8_t>(out[start + i]) ^ (*mask)[i % 4]);
  }
}

std::string close_payload(std::uint16_t code, std::string_view reason) {
  std::string p;
  p.push_back(static_cast<char>((code >> 8) & 0xFFU));
  p.push_back(static_cast<char>(code & 0xFFU));
  std::size_t n = std::min(reason.size(), kMaxControlPayload - 2);
  // Do not cut a multi-byte character in half: back up to the start of the sequence.
  while (n > 0 && n < reason.size() && (static_cast<std::uint8_t>(reason[n]) & 0xC0U) == 0x80U) {
    --n;
  }
  p.append(reason.substr(0, n));
  return p;
}

void Decoder::feed(std::span<const std::uint8_t> bytes) {
  if (finished_ || bytes.empty()) return;
  // Drop consumed bytes before growing, so the buffer stays about one frame long.
  if (pos_ > 0 && (pos_ == buf_.size() || pos_ >= 16 * 1024)) {
    buf_.erase(0, pos_);
    pos_ = 0;
  }
  buf_.append(reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

Event Decoder::fail(std::uint16_t code, std::string why) {
  finished_ = true;
  buf_.clear();
  pos_ = 0;
  message_.clear();
  return Event{Event::Kind::kError, std::move(why), code};
}

std::optional<Event> Decoder::next() {
  using K = Event::Kind;
  while (!finished_) {
    const std::size_t avail = buf_.size() - pos_;
    if (avail < 2) return std::nullopt;
    const auto* p = reinterpret_cast<const std::uint8_t*>(buf_.data()) + pos_;

    const bool fin = (p[0] & 0x80U) != 0;
    const std::uint8_t op = p[0] & 0x0FU;
    const bool masked = (p[1] & 0x80U) != 0;
    const std::uint8_t len7 = p[1] & 0x7FU;

    // Header checks that need only the first two bytes: fail as early as possible.
    if ((p[0] & 0x70U) != 0) {
      return fail(close_code::kProtocolError, "reserved bits set (no extension negotiated)");
    }
    if (!known_opcode(op)) return fail(close_code::kProtocolError, "reserved opcode");
    if (role_ == Role::kServer && !masked) {
      return fail(close_code::kProtocolError, "client frame is not masked");
    }
    if (role_ == Role::kClient && masked) {
      return fail(close_code::kProtocolError, "server frame is masked");
    }
    if (is_control(op)) {
      if (!fin) return fail(close_code::kProtocolError, "fragmented control frame");
      if (len7 > kMaxControlPayload) {
        return fail(close_code::kProtocolError, "control frame payload over 125 bytes");
      }
    } else if (op == 0x0 && !in_message_) {
      return fail(close_code::kProtocolError, "continuation frame without a message");
    } else if (op != 0x0 && in_message_) {
      return fail(close_code::kProtocolError, "new message inside a fragmented message");
    }

    std::size_t header = 2;
    std::uint64_t len = len7;
    if (len7 == 126) {
      if (avail < 4) return std::nullopt;
      len = (std::uint64_t{p[2]} << 8) | p[3];
      if (len < 126) return fail(close_code::kProtocolError, "payload length not minimal");
      header = 4;
    } else if (len7 == 127) {
      if (avail < 10) return std::nullopt;
      len = 0;
      for (int i = 0; i < 8; ++i) len = (len << 8) | p[2 + i];
      if ((len >> 63) != 0) {
        return fail(close_code::kProtocolError, "payload length has the top bit set");
      }
      if (len <= 0xFFFF) return fail(close_code::kProtocolError, "payload length not minimal");
      header = 10;
    }
    if (!is_control(op) && len > limits_.max_message_bytes - message_.size()) {
      return fail(close_code::kMessageTooBig, "message over the size limit");
    }
    const std::size_t mask_len = masked ? 4 : 0;
    const std::size_t total = header + mask_len + static_cast<std::size_t>(len);
    if (avail < total) return std::nullopt;

    std::string payload(reinterpret_cast<const char*>(p + header + mask_len),
                        static_cast<std::size_t>(len));
    if (masked) {
      const std::uint8_t* m = p + header;
      for (std::size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<char>(static_cast<std::uint8_t>(payload[i]) ^ m[i % 4]);
      }
    }
    pos_ += total;

    switch (static_cast<Opcode>(op)) {
      case Opcode::kPing:
        return Event{K::kPing, std::move(payload), 0};
      case Opcode::kPong:
        return Event{K::kPong, std::move(payload), 0};
      case Opcode::kClose: {
        if (payload.size() == 1) return fail(close_code::kProtocolError, "1-byte close payload");
        std::uint16_t code = close_code::kNoStatus;
        std::string reason;
        if (payload.size() >= 2) {
          code = static_cast<std::uint16_t>((static_cast<std::uint8_t>(payload[0]) << 8) |
                                            static_cast<std::uint8_t>(payload[1]));
          if (!valid_close_code(code)) {
            return fail(close_code::kProtocolError, "invalid close code");
          }
          reason = payload.substr(2);
          if (!valid_utf8(reason)) {
            return fail(close_code::kInvalidPayload, "close reason is not UTF-8");
          }
        }
        finished_ = true;
        buf_.clear();
        pos_ = 0;
        return Event{K::kClose, std::move(reason), code};
      }
      case Opcode::kText:
      case Opcode::kBinary:
      case Opcode::kContinuation: {
        if (op != 0x0) {
          in_message_ = true;
          message_op_ = static_cast<Opcode>(op);
          message_.clear();
        }
        message_.append(payload);
        if (!fin) continue;  // wait for the remaining fragments
        in_message_ = false;
        Event ev{message_op_ == Opcode::kText ? K::kText : K::kBinary, std::move(message_), 0};
        message_.clear();
        if (ev.kind == K::kText && !valid_utf8(ev.payload)) {
          return fail(close_code::kInvalidPayload, "text message is not valid UTF-8");
        }
        return ev;
      }
    }
  }
  return std::nullopt;
}

}  // namespace rcs::bridge::ws
