// WebSocket layer: RFC 6455 example vectors (sections 1.3, 4.2.2 and 5.7), RFC 4648 base64
// vectors, FIPS 180 SHA-1, UTF-8 edge cases, and each protocol rule the decoder enforces.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "rcs/bridge/utf8.hpp"
#include "rcs/bridge/ws_frame.hpp"
#include "rcs/bridge/ws_handshake.hpp"

namespace {

using namespace rcs::bridge;
using namespace rcs::bridge::ws;

std::string bytes(std::initializer_list<int> b) {
  std::string s;
  for (int x : b) s.push_back(static_cast<char>(x));
  return s;
}

std::string hex(const std::vector<std::uint8_t>& v) {
  static const char* d = "0123456789abcdef";
  std::string s;
  for (auto b : v) {
    s.push_back(d[b >> 4]);
    s.push_back(d[b & 15]);
  }
  return s;
}

std::vector<Event> decode_all(Decoder& d, const std::string& in, std::size_t chunk = 0) {
  std::vector<Event> out;
  if (chunk == 0) chunk = in.size() == 0 ? 1 : in.size();
  for (std::size_t pos = 0; pos < in.size(); pos += chunk) {
    d.feed(std::string_view(in).substr(pos, chunk));
    while (auto e = d.next()) out.push_back(*e);
  }
  return out;
}

Event one(Decoder::Role role, const std::string& in, std::size_t limit = 64 * 1024) {
  Decoder d(role, Decoder::Limits{limit});
  auto ev = decode_all(d, in);
  EXPECT_EQ(ev.size(), 1U);
  return ev.empty() ? Event{} : ev.front();
}

// ---------------------------------------------------------------------------------------------
// base64, SHA-1, Sec-WebSocket-Accept

TEST(Base64, Rfc4648Vectors) {
  const std::pair<const char*, const char*> v[] = {{"", ""},
                                                   {"f", "Zg=="},
                                                   {"fo", "Zm8="},
                                                   {"foo", "Zm9v"},
                                                   {"foob", "Zm9vYg=="},
                                                   {"fooba", "Zm9vYmE="},
                                                   {"foobar", "Zm9vYmFy"}};
  for (auto [plain, enc] : v) {
    const std::string p(plain);
    EXPECT_EQ(base64_encode({reinterpret_cast<const std::uint8_t*>(p.data()), p.size()}), enc);
    const auto back = base64_decode(enc);
    ASSERT_TRUE(back) << enc;
    EXPECT_EQ(std::string(back->begin(), back->end()), p);
  }
}

TEST(Base64, RejectsNonCanonicalAndMalformed) {
  for (const char* bad : {"Zg=", "Zm9v!A==", "Zg==Zg==", "Zh==", "Zm9=", "=Zm9", "Z===", "Zm 9"}) {
    EXPECT_FALSE(base64_decode(bad)) << bad;
  }
}

TEST(Sha1, Fips180Vector) {
  EXPECT_EQ(hex(sha1("abc")), "a9993e364706816aba3e25717850c26c9cd0d89d");
  EXPECT_EQ(hex(sha1("")), "da39a3ee5e6b4b0d3255bfef95601890afd80709");
}

TEST(Handshake, AcceptKeyRfc6455Example) {
  // RFC 6455 section 1.3.
  EXPECT_EQ(accept_key("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
}

// ---------------------------------------------------------------------------------------------
// Opening handshake

const std::string kRfcRequest =
    "GET /chat HTTP/1.1\r\n"
    "Host: server.example.com\r\n"
    "Upgrade: websocket\r\n"
    "Connection: Upgrade\r\n"
    "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
    "Origin: http://example.com\r\n"
    "Sec-WebSocket-Protocol: chat, superchat\r\n"
    "Sec-WebSocket-Version: 13\r\n"
    "\r\n";

HandshakeConfig allow(std::string origin) {
  HandshakeConfig c;
  c.origins.allowed.push_back(std::move(origin));
  return c;
}

TEST(Handshake, Rfc6455ExampleIsAcceptedWithoutSubprotocol) {
  const auto r = process_handshake(kRfcRequest, allow("http://example.com"));
  ASSERT_EQ(r.kind, HandshakeResult::Kind::kAccept) << r.reason;
  EXPECT_EQ(r.status, 101);
  EXPECT_EQ(r.consumed, kRfcRequest.size());
  EXPECT_EQ(r.target, "/chat");
  EXPECT_EQ(r.response,
            "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
            "Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n\r\n");
}

TEST(Handshake, WaitsForTheWholeHeadAndLeavesFollowingBytes) {
  for (std::size_t n = 0; n < kRfcRequest.size(); ++n) {
    EXPECT_EQ(process_handshake(kRfcRequest.substr(0, n), allow("http://example.com")).kind,
              HandshakeResult::Kind::kIncomplete)
        << n;
  }
  const auto r = process_handshake(kRfcRequest + "\x81\x85", allow("http://example.com"));
  ASSERT_EQ(r.kind, HandshakeResult::Kind::kAccept);
  EXPECT_EQ(r.consumed, kRfcRequest.size());
}

TEST(Handshake, TokensAndNamesAreCaseInsensitive) {
  const std::string req =
      "GET / HTTP/1.1\r\nhost: x\r\nUPGRADE: WebSocket\r\nconnection: keep-alive, Upgrade\r\n"
      "sec-websocket-key: dGhlIHNhbXBsZSBub25jZQ==\r\nSEC-WEBSOCKET-VERSION: 13\r\n\r\n";
  EXPECT_EQ(process_handshake(req, {}).kind, HandshakeResult::Kind::kAccept);
}

struct Bad {
  std::string request;
  int status;
};

TEST(Handshake, RefusesBadRequestsWithTheRightStatus) {
  const std::string key = "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n";
  const std::string up = "Upgrade: websocket\r\nConnection: Upgrade\r\n";
  const std::string ver = "Sec-WebSocket-Version: 13\r\n";
  const std::vector<Bad> cases = {
      {"POST / HTTP/1.1\r\nHost: x\r\n" + up + key + ver + "\r\n", 405},
      {"GET / HTTP/1.0\r\nHost: x\r\n" + up + key + ver + "\r\n", 505},
      {"GET / HTTP/2.0\r\nHost: x\r\n" + up + key + ver + "\r\n", 505},
      {"GET / HTTX/1.1\r\nHost: x\r\n" + up + key + ver + "\r\n", 400},
      {"GET /  HTTP/1.1\r\nHost: x\r\n" + up + key + ver + "\r\n", 400},
      {"GET / HTTP/1.1\r\n" + up + key + ver + "\r\n", 400},                        // no Host
      {"GET / HTTP/1.1\r\nHost: x\r\nHost: y\r\n" + up + key + ver + "\r\n", 400},  // two Hosts
      {"GET /metrics HTTP/1.1\r\nHost: x\r\n\r\n", 426},                            // plain HTTP
      {"GET / HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: close\r\n" + key + ver +
           "\r\n",
       400},
      {"GET / HTTP/1.1\r\nHost: x\r\n" + up + key + "Sec-WebSocket-Version: 8\r\n\r\n", 426},
      {"GET / HTTP/1.1\r\nHost: x\r\n" + up + ver + "\r\n", 400},  // no key
      {"GET / HTTP/1.1\r\nHost: x\r\n" + up + "Sec-WebSocket-Key: c2hvcnQ=\r\n" + ver + "\r\n",
       400},  // key is not 16 bytes
      {"GET / HTTP/1.1\r\nHost: x\r\n" + up + key + key + ver + "\r\n", 400},
      {"GET / HTTP/1.1\r\nHost: x\r\n folded\r\n" + up + key + ver + "\r\n", 400},
      {"GET / HTTP/1.1\r\nHost: x\r\nBad Name: y\r\n" + up + key + ver + "\r\n", 400},
      {"GET / HTTP/1.1\r\nHost: x\r\n" + up + key + ver + "Origin: http://evil.example\r\n\r\n",
       403},
  };
  for (const auto& c : cases) {
    const auto r = process_handshake(c.request, {});
    EXPECT_EQ(r.kind, HandshakeResult::Kind::kReject) << c.request;
    EXPECT_EQ(r.status, c.status) << c.request << " -> " << r.reason;
    EXPECT_EQ(r.response.rfind("HTTP/1.1 " + std::to_string(c.status), 0), 0U) << r.response;
  }
  const auto v8 = process_handshake(cases[9].request, {});
  EXPECT_NE(v8.response.find("Sec-WebSocket-Version: 13\r\n"), std::string::npos);
}

TEST(Handshake, RefusesAnOverlongHeadEvenBeforeItEnds) {
  HandshakeConfig c;
  c.max_header_bytes = 256;
  const std::string head = "GET / HTTP/1.1\r\nX-Long: " + std::string(300, 'a');
  const auto r = process_handshake(head, c);
  EXPECT_EQ(r.kind, HandshakeResult::Kind::kReject);
  EXPECT_EQ(r.status, 431);
}

TEST(Origin, LoopbackPagesByDefaultAndExplicitOthers) {
  OriginPolicy p;  // loopback allowed by default
  for (const char* ok : {"http://localhost:5173", "http://localhost", "https://LOCALHOST:443",
                         "http://127.0.0.1:8080", "http://[::1]:5173"}) {
    EXPECT_TRUE(origin_allowed(ok, p)) << ok;
  }
  for (const char* no :
       {"http://localhost.evil.example", "http://evil.example", "http://127.0.0.2", "null",
        "file://", "http://localhost:51x3", "ftp://localhost", "http://localhost/path"}) {
    EXPECT_FALSE(origin_allowed(no, p)) << no;
  }
  p.allowed = {"https://user.github.io"};
  EXPECT_TRUE(origin_allowed("https://user.github.io", p));
  EXPECT_FALSE(origin_allowed("https://other.github.io", p));
  p.allow_loopback = false;
  EXPECT_FALSE(origin_allowed("http://localhost:5173", p));
  p.allow_any = true;
  EXPECT_TRUE(origin_allowed("http://evil.example", p));
}

// ---------------------------------------------------------------------------------------------
// Frames: RFC 6455 section 5.7 examples

const std::string kHelloUnmasked = bytes({0x81, 0x05, 0x48, 0x65, 0x6c, 0x6c, 0x6f});
const std::string kHelloMasked =
    bytes({0x81, 0x85, 0x37, 0xfa, 0x21, 0x3d, 0x7f, 0x9f, 0x4d, 0x51, 0x58});
const Mask kRfcMask{0x37, 0xfa, 0x21, 0x3d};

TEST(Frames, Rfc6455Examples) {
  using K = Event::Kind;
  // A single-frame unmasked text message (a server frame: decoded in the client role).
  auto e = one(Decoder::Role::kClient, kHelloUnmasked);
  EXPECT_EQ(e.kind, K::kText);
  EXPECT_EQ(e.payload, "Hello");
  // A single-frame masked text message (a client frame).
  e = one(Decoder::Role::kServer, kHelloMasked);
  EXPECT_EQ(e.kind, K::kText);
  EXPECT_EQ(e.payload, "Hello");
  // A fragmented unmasked text message.
  e = one(Decoder::Role::kClient, bytes({0x01, 0x03, 0x48, 0x65, 0x6c, 0x80, 0x02, 0x6c, 0x6f}));
  EXPECT_EQ(e.kind, K::kText);
  EXPECT_EQ(e.payload, "Hello");
  // Unmasked ping, masked pong.
  e = one(Decoder::Role::kClient, bytes({0x89, 0x05, 0x48, 0x65, 0x6c, 0x6c, 0x6f}));
  EXPECT_EQ(e.kind, K::kPing);
  EXPECT_EQ(e.payload, "Hello");
  e = one(Decoder::Role::kServer,
          bytes({0x8a, 0x85, 0x37, 0xfa, 0x21, 0x3d, 0x7f, 0x9f, 0x4d, 0x51, 0x58}));
  EXPECT_EQ(e.kind, K::kPong);
  EXPECT_EQ(e.payload, "Hello");
  // 256 bytes binary in one unmasked frame: 0x82 0x7E 0x0100.
  const std::string b256(256, '\x5a');
  e = one(Decoder::Role::kClient, bytes({0x82, 0x7e, 0x01, 0x00}) + b256);
  EXPECT_EQ(e.kind, K::kBinary);
  EXPECT_EQ(e.payload, b256);
  // 64 KiB binary in one unmasked frame: 0x82 0x7F 0x0000000000010000.
  const std::string b64k(65536, '\x33');
  e = one(Decoder::Role::kClient, bytes({0x82, 0x7f, 0, 0, 0, 0, 0, 0x01, 0x00, 0x00}) + b64k);
  EXPECT_EQ(e.kind, K::kBinary);
  EXPECT_EQ(e.payload.size(), 65536U);
}

TEST(Frames, EncoderWritesTheRfcBytes) {
  std::string out;
  encode_frame(Opcode::kText, "Hello", out);
  EXPECT_EQ(out, kHelloUnmasked);
  out.clear();
  encode_frame(Opcode::kText, "Hello", out, &kRfcMask);
  EXPECT_EQ(out, kHelloMasked);
  out.clear();
  encode_frame(Opcode::kBinary, std::string(256, 'x'), out);
  EXPECT_EQ(out.substr(0, 4), bytes({0x82, 0x7e, 0x01, 0x00}));
  out.clear();
  encode_frame(Opcode::kBinary, std::string(65536, 'x'), out);
  EXPECT_EQ(out.substr(0, 10), bytes({0x82, 0x7f, 0, 0, 0, 0, 0, 0x01, 0x00, 0x00}));
  out.clear();
  encode_frame(Opcode::kText, "Hel", out, nullptr, false);
  EXPECT_EQ(out, bytes({0x01, 0x03, 0x48, 0x65, 0x6c}));
}

TEST(Frames, ByteByByteGivesTheSameEvents) {
  std::string stream;
  encode_frame(Opcode::kText, "first", stream, &kRfcMask);
  encode_frame(Opcode::kPing, "p", stream, &kRfcMask);
  encode_frame(Opcode::kBinary, std::string(300, 'b'), stream, &kRfcMask, false);
  encode_frame(Opcode::kPong, "", stream, &kRfcMask);
  encode_frame(Opcode::kContinuation, "end", stream, &kRfcMask);
  encode_frame(Opcode::kClose, close_payload(1000, "bye"), stream, &kRfcMask);
  for (std::size_t chunk : {std::size_t{1}, std::size_t{2}, std::size_t{7}, stream.size()}) {
    Decoder d(Decoder::Role::kServer);
    const auto ev = decode_all(d, stream, chunk);
    ASSERT_EQ(ev.size(), 5U) << chunk;
    EXPECT_EQ(ev[0].payload, "first");
    EXPECT_EQ(ev[1].kind, Event::Kind::kPing);
    EXPECT_EQ(ev[2].kind, Event::Kind::kPong);  // control frame between fragments
    EXPECT_EQ(ev[3].kind, Event::Kind::kBinary);
    EXPECT_EQ(ev[3].payload, std::string(300, 'b') + "end");
    EXPECT_EQ(ev[4].kind, Event::Kind::kClose);
    EXPECT_EQ(ev[4].code, 1000);
    EXPECT_EQ(ev[4].payload, "bye");
    EXPECT_TRUE(d.finished());
  }
}

struct BadFrame {
  const char* what;
  std::string bytes;
  std::uint16_t code;
};

TEST(Frames, ProtocolViolationsGiveTheRightCloseCode) {
  std::string masked_too_big = bytes({0x82, 0xfe, 0x40, 0x01});  // 16385 bytes announced
  std::string frag_too_big;
  encode_frame(Opcode::kText, std::string(9000, 'a'), frag_too_big, &kRfcMask, false);
  encode_frame(Opcode::kContinuation, std::string(9000, 'a'), frag_too_big, &kRfcMask);
  std::string close_bad_code;
  encode_frame(Opcode::kClose, close_payload(1005, ""), close_bad_code, &kRfcMask);
  std::string close_bad_reason;
  encode_frame(Opcode::kClose, bytes({0x03, 0xe8, 0xc0, 0xaf}), close_bad_reason, &kRfcMask);
  std::string bad_utf8;
  encode_frame(Opcode::kText, bytes({0xce, 0xba, 0xc0, 0xaf}), bad_utf8, &kRfcMask);
  std::string cont_first;
  encode_frame(Opcode::kContinuation, "x", cont_first, &kRfcMask);
  std::string text_in_text;
  encode_frame(Opcode::kText, "a", text_in_text, &kRfcMask, false);
  encode_frame(Opcode::kText, "b", text_in_text, &kRfcMask);
  std::string frag_ping;
  encode_frame(Opcode::kPing, "a", frag_ping, &kRfcMask, false);
  std::string close_one_byte;
  encode_frame(Opcode::kClose, "\x03", close_one_byte, &kRfcMask);

  const std::vector<BadFrame> cases = {
      {"unmasked client frame", kHelloUnmasked, 1002},
      {"RSV1 set", bytes({0xc1, 0x80, 0, 0, 0, 0}), 1002},
      {"RSV3 set", bytes({0x91, 0x80, 0, 0, 0, 0}), 1002},
      {"reserved opcode 3", bytes({0x83, 0x80, 0, 0, 0, 0}), 1002},
      {"reserved opcode 0xB", bytes({0x8b, 0x80, 0, 0, 0, 0}), 1002},
      {"fragmented ping", frag_ping, 1002},
      {"ping of 126 bytes", bytes({0x89, 0xfe, 0x00, 0x7e}), 1002},
      {"continuation first", cont_first, 1002},
      {"text inside text", text_in_text, 1002},
      {"16-bit length below 126", bytes({0x81, 0xfe, 0x00, 0x05}), 1002},
      {"64-bit length below 65536", bytes({0x82, 0xff, 0, 0, 0, 0, 0, 0, 0x01, 0x00}), 1002},
      {"64-bit length top bit", bytes({0x82, 0xff, 0x80, 0, 0, 0, 0, 0, 0, 0}), 1002},
      {"1-byte close", close_one_byte, 1002},
      {"close code 1005 on the wire", close_bad_code, 1002},
      {"frame over the limit", masked_too_big, 1009},
      {"message over the limit", frag_too_big, 1009},
      {"text not UTF-8", bad_utf8, 1007},
      {"close reason not UTF-8", close_bad_reason, 1007},
  };
  for (const auto& c : cases) {
    Decoder d(Decoder::Role::kServer, Decoder::Limits{16 * 1024});
    d.feed(c.bytes);
    std::optional<Event> e;
    while (auto x = d.next()) e = x;
    ASSERT_TRUE(e) << c.what;
    EXPECT_EQ(e->kind, Event::Kind::kError) << c.what;
    EXPECT_EQ(e->code, c.code) << c.what << ": " << e->payload;
    EXPECT_TRUE(d.finished());
    d.feed(kHelloMasked);
    EXPECT_FALSE(d.next()) << c.what;
  }
  // The client role refuses masked frames.
  EXPECT_EQ(one(Decoder::Role::kClient, kHelloMasked).code, 1002);
}

TEST(Frames, SizeLimitIsCheckedBeforeThePayloadArrives) {
  Decoder d(Decoder::Role::kServer, Decoder::Limits{1000});
  d.feed(bytes({0x82, 0xfe, 0x03, 0xe9}));  // 1001 bytes announced, none sent
  const auto e = d.next();
  ASSERT_TRUE(e);
  EXPECT_EQ(e->code, 1009);
}

TEST(Frames, Utf8SplitAcrossFragmentsIsValid) {
  const std::string euro = "\xe2\x82\xac";  // U+20AC in three bytes
  std::string s;
  encode_frame(Opcode::kText, euro.substr(0, 1), s, &kRfcMask, false);
  encode_frame(Opcode::kContinuation, euro.substr(1), s, &kRfcMask);
  const auto e = one(Decoder::Role::kServer, s);
  EXPECT_EQ(e.kind, Event::Kind::kText);
  EXPECT_EQ(e.payload, euro);
}

TEST(Frames, CloseFrames) {
  std::string empty_close;
  encode_frame(Opcode::kClose, "", empty_close, &kRfcMask);
  auto e = one(Decoder::Role::kServer, empty_close);
  EXPECT_EQ(e.kind, Event::Kind::kClose);
  EXPECT_EQ(e.code, close_code::kNoStatus);
  for (int c : {1000, 1001, 1002, 1003, 1007, 1008, 1009, 1010, 1011, 3000, 3999, 4000, 4999}) {
    EXPECT_TRUE(valid_close_code(static_cast<std::uint16_t>(c))) << c;
  }
  for (int c :
       {0, 999, 1004, 1005, 1006, 1012, 1013, 1014, 1015, 1016, 1100, 2000, 2999, 5000, 65535}) {
    EXPECT_FALSE(valid_close_code(static_cast<std::uint16_t>(c))) << c;
  }
  // A long reason is cut to fit 125 bytes, never inside a UTF-8 sequence.
  std::string reason;
  for (int i = 0; i < 100; ++i) reason += "\xc3\xa9";  // 200 bytes of 'e acute'
  const std::string p = close_payload(1000, reason);
  EXPECT_LE(p.size(), kMaxControlPayload);
  EXPECT_TRUE(valid_utf8(p.substr(2)));
}

// ---------------------------------------------------------------------------------------------
// UTF-8

TEST(Utf8, AcceptsWellFormedText) {
  for (const char* ok : {"", "ascii", "\xce\xba\xe1\xbd\xb9\xcf\x83\xce\xbc\xce\xb5",
                         "\xf0\x9f\x98\x80", "\xef\xbf\xbf", "\xf4\x8f\xbf\xbf", "\xed\x9f\xbf"}) {
    EXPECT_TRUE(valid_utf8(ok)) << ok;
  }
}

TEST(Utf8, RejectsMalformedText) {
  for (const char* bad : {"\x80", "\xbf", "\xc0\xaf", "\xc1\xbf", "\xe0\x80\xaf", "\xe0\x9f\xbf",
                          "\xed\xa0\x80", "\xed\xbf\xbf", "\xf0\x80\x80\xaf", "\xf4\x90\x80\x80",
                          "\xf5\x80\x80\x80", "\xff", "\xe2\x82", "\xf0\x9f\x98", "a\xc3"}) {
    EXPECT_FALSE(valid_utf8(bad)) << testing::PrintToString(std::string(bad));
  }
}

}  // namespace
