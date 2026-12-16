#include "rcs/bridge/utf8.hpp"

#include <cstddef>
#include <cstdint>

namespace rcs::bridge {

bool valid_utf8(std::string_view s) noexcept {
  const auto* p = reinterpret_cast<const std::uint8_t*>(s.data());
  const std::size_t n = s.size();
  std::size_t i = 0;
  auto cont = [&](std::size_t k) { return k < n && (p[k] & 0xC0U) == 0x80U; };
  while (i < n) {
    const std::uint8_t c = p[i];
    if (c < 0x80U) {
      ++i;
      continue;
    }
    // The second byte's allowed range depends on the lead byte (Table 3-7 of the Unicode
    // standard); it rules out overlong forms, surrogates and code points above U+10FFFF.
    std::uint8_t lo = 0x80U;
    std::uint8_t hi = 0xBFU;
    std::size_t len = 0;
    if (c >= 0xC2U && c <= 0xDFU) {
      len = 2;
    } else if (c >= 0xE0U && c <= 0xEFU) {
      len = 3;
      if (c == 0xE0U) lo = 0xA0U;  // no overlong 3-byte forms
      if (c == 0xEDU) hi = 0x9FU;  // no surrogates
    } else if (c >= 0xF0U && c <= 0xF4U) {
      len = 4;
      if (c == 0xF0U) lo = 0x90U;  // no overlong 4-byte forms
      if (c == 0xF4U) hi = 0x8FU;  // nothing above U+10FFFF
    } else {
      return false;  // 0x80..0xC1 (continuation or overlong 2-byte lead) and 0xF5..0xFF
    }
    if (i + 1 >= n || p[i + 1] < lo || p[i + 1] > hi) return false;
    for (std::size_t k = 2; k < len; ++k) {
      if (!cont(i + k)) return false;
    }
    i += len;
  }
  return true;
}

}  // namespace rcs::bridge
