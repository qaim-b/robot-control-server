#!/usr/bin/env python3
"""Writes the seed corpus of rcs_bridge_fuzz_ws (tests/bridge/fuzz/seeds).

Each seed is: one byte that picks the read size (1..64), then a byte stream as a viewer would
send it: an HTTP upgrade request and/or WebSocket client frames (masked). See fuzz_ws.cpp.

    python3 tests/bridge/fuzz/make_seeds.py
"""

from __future__ import annotations

import json
import struct
from pathlib import Path

HERE = Path(__file__).resolve().parent
MASK = bytes([0x37, 0xFA, 0x21, 0x3D])

REQUEST = (b"GET / HTTP/1.1\r\nHost: localhost:8765\r\nUpgrade: websocket\r\n"
           b"Connection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
           b"Sec-WebSocket-Version: 13\r\nOrigin: http://localhost:5173\r\n\r\n")


def frame(opcode: int, payload: bytes, fin: bool = True, mask: bytes | None = MASK,
          rsv: int = 0) -> bytes:
    b0 = (0x80 if fin else 0) | (rsv << 4) | opcode
    n = len(payload)
    mbit = 0x80 if mask is not None else 0
    if n < 126:
        head = bytes([b0, mbit | n])
    elif n <= 0xFFFF:
        head = bytes([b0, mbit | 126]) + struct.pack(">H", n)
    else:
        head = bytes([b0, mbit | 127]) + struct.pack(">Q", n)
    if mask is None:
        return head + payload
    return head + mask + bytes(c ^ mask[i % 4] for i, c in enumerate(payload))


def cmd(id_: str, name: str, **args) -> bytes:
    m = {"type": "command", "id": id_, "cmd": name}
    if args:
        m["args"] = args
    return json.dumps(m).encode()


SEEDS: dict[str, bytes] = {
    "handshake_only": b"\x10" + REQUEST,
    "handshake_send_job": b"\x07" + REQUEST + frame(1, cmd("c1", "send_job", item="box_11")),
    "handshake_estop_close": b"\x03" + REQUEST + frame(1, cmd("c2", "estop"))
    + frame(8, struct.pack(">H", 1000) + b"bye"),
    "commands_all": b"\x40" + b"".join(frame(1, cmd(f"c{i}", n, **a)) for i, (n, a) in enumerate([
        ("send_job", {"item": "box_00"}), ("stop", {}), ("estop", {}), ("reset", {}),
        ("send_job", {"item": "nope"}), ("dance", {}), ("estop", {})])),
    "fragmented_text_with_ping": b"\x05" + frame(1, b'{"type":"comm', fin=False)
    + frame(9, b"ping") + frame(0, b'and","id":"c9","cmd":"estop"}'),
    "binary": b"\x20" + frame(2, bytes(range(40))),
    "malformed_json": b"\x20" + frame(1, b'{"type": "command", "id": 1, }'),
    "unicode_escapes": b"\x20" + frame(
        1, '{"type":"command","id":"\\u00e9\\ud83d\\ude00","cmd":"estop"}'.encode()),
    "len16": b"\x40" + frame(1, cmd("c3", "send_job", item="x" * 200)),
    "unmasked": b"\x40" + frame(1, b"hello", mask=None),
    "rsv_bit": b"\x40" + frame(1, b"hello", rsv=4),
    "bad_utf8": b"\x40" + frame(1, b"\xc0\xaf"),
    "close_1byte": b"\x40" + frame(8, b"\x03"),
    "plain_http": b"\x40" + b"GET /metrics HTTP/1.1\r\nHost: x\r\n\r\n",
    "deep_json": b"\x40" + frame(1, b"[" * 20 + b"]" * 20),
}


def main() -> None:
    out = HERE / "seeds"
    out.mkdir(exist_ok=True)
    for name, data in SEEDS.items():
        (out / f"{name}.bin").write_bytes(data)
    print(f"wrote {len(SEEDS)} seeds to {out}")


if __name__ == "__main__":
    main()
