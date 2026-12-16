// libFuzzer target for the msgpack decoders (build with the `fuzz` preset).
//
// For every input it checks properties, not just "does not crash":
//   1. decode_request never crashes; a failure always carries a non-OK code.
//   2. Whatever decodes re-encodes to bytes that decode again, and encoding is a fixed point
//      after one round (encode(decode(encode(x))) == encode(x)).
//   3. The same for decode_reply and decode_state (the client-side decoders).
//   4. The whole server request path (decode -> idempotency cache -> validate -> dispatch ->
//      encode) always produces a reply that the client decoder accepts.
// A violated property calls __builtin_trap(), which libFuzzer reports as a crash.
//
// The same function runs in the normal unit tests over tests/api/fuzz/seeds and
// tests/api/fuzz/regressions (test_fuzz_regressions.cpp).
#include <cstddef>
#include <cstdint>

#include "rcs/api/codec.hpp"
#include "rcs/api/request_handler.hpp"
#include "rcs/api/validation.hpp"

namespace {

using namespace rcs::api;

void check(bool ok) {
  if (!ok) __builtin_trap();
}

class NullBackend : public CommandSink, public StateSource {
 public:
  SubmitResult submit(const MotionCommand& c) override {
    // Exercise all three outcomes deterministically.
    switch (c.index() % 3) {
      case 0:
        return SubmitResult::accepted(++n_);
      case 1:
        return SubmitResult::busy();
      default:
        return SubmitResult::invalid("fuzz");
    }
  }
  SubmitResult stop() override { return SubmitResult::accepted(); }
  SubmitResult estop() override { return SubmitResult::accepted(); }
  SubmitResult reset() override { return SubmitResult::accepted(); }
  SubmitResult set_payload(const SetPayload&) override { return SubmitResult::accepted(); }
  RobotStateSnapshot snapshot() const override { return {}; }

 private:
  std::uint64_t n_ = 0;
};

template <class T, class Dec>
void round_trip(const T& value, Dec decode) {
  const Bytes once = [&] {
    Bytes b;
    if constexpr (std::is_same_v<T, Request>) encode_request(value, b);
    if constexpr (std::is_same_v<T, Reply>) encode_reply(value, b);
    if constexpr (std::is_same_v<T, RobotStateSnapshot>) encode_state(value, b);
    return b;
  }();
  auto again = decode(ByteView(once));
  check(static_cast<bool>(again));
  Bytes twice;
  if constexpr (std::is_same_v<T, Request>) encode_request(*again.value, twice);
  if constexpr (std::is_same_v<T, Reply>) encode_reply(*again.value, twice);
  if constexpr (std::is_same_v<T, RobotStateSnapshot>) encode_state(*again.value, twice);
  check(once == twice);
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  const ByteView in(data, size);

  auto req = decode_request(in);
  if (req) {
    (void)validate(req.value->command, ValidationLimits{});
    round_trip(*req.value, decode_request);
  } else {
    check(req.error.code != ErrorCode::kOk);
  }

  if (auto rep = decode_reply(in)) round_trip(*rep.value, decode_reply);
  if (auto st = decode_state(in)) round_trip(*st.value, decode_state);

  NullBackend backend;
  RequestHandler handler(
      {ValidationLimits{}, IdempotencyCache::Config{4, std::chrono::seconds{60}}}, backend,
      backend);
  Bytes out;
  handler.handle("fuzz", in, out);
  handler.handle("fuzz", in, out);  // second time: the idempotency-cache path
  auto reply = decode_reply(out);
  check(static_cast<bool>(reply));
  return 0;
}
