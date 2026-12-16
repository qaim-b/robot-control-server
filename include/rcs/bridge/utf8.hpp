// UTF-8 validation (RFC 3629), shared by the WebSocket decoder (text frames and close reasons
// must be valid UTF-8, RFC 6455 section 8.1) and the JSON parser.
#pragma once

#include <string_view>

namespace rcs::bridge {

// True if `s` is well-formed UTF-8: no overlong forms, no UTF-16 surrogates (U+D800..U+DFFF),
// nothing above U+10FFFF, no truncated sequence at the end.
bool valid_utf8(std::string_view s) noexcept;

}  // namespace rcs::bridge
