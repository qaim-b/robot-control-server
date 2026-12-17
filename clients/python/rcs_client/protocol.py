"""Wire format of the robot-control-server API (see docs/protocol.md).

Requests, replies and state messages are msgpack maps with string keys. Every message carries
``schema_version``.
"""
from __future__ import annotations

import enum
from dataclasses import dataclass, field
from typing import Any, Dict, Mapping, Optional, Tuple

import msgpack

SCHEMA_VERSION = 1


class ErrorCode(enum.IntEnum):
    """The ``code`` field of a reply. Values are fixed; new codes are only ever appended."""

    OK = 0
    BUSY = 1
    INVALID_ARGUMENT = 2
    UNKNOWN_COMMAND = 3
    BAD_SCHEMA_VERSION = 4
    MALFORMED = 5
    REJECTED = 6
    ID_REUSED = 7
    INTERNAL = 8


class RobotMode(enum.IntEnum):
    IDLE = 0
    PLANNING = 1
    MOVING = 2
    STOPPING = 3
    FAULT = 4
    ESTOP = 5
    RECOVERING = 6


class ProtocolError(ValueError):
    """A message from the server did not have the documented shape."""


@dataclass(frozen=True)
class RobotState:
    sequence: int
    timestamp_ns: int
    mode: RobotMode
    fault_code: int
    job_id: int
    q: Tuple[float, ...]
    qd: Tuple[float, ...]
    tau: Tuple[float, ...]
    # M5 (optional on the wire): each scene item's pose (x, y, z, qw, qx, qy, qz), and the
    # index of the item on the suction cup (-1 = none).
    items: Tuple[Tuple[float, ...], ...] = ()
    held_item: int = -1

    @classmethod
    def from_map(cls, m: Mapping[str, Any]) -> "RobotState":
        try:
            vecs = [tuple(float(x) for x in m[k]) for k in ("q", "qd", "tau")]
            if any(len(v) != 6 for v in vecs):
                raise ProtocolError("state vectors must have 6 elements")
            mode = m["mode"]
            items = tuple(tuple(float(x) for x in p) for p in m.get("items", ()))
            if any(len(p) != 7 for p in items):
                raise ProtocolError("state items must have 7 elements")
            return cls(
                sequence=int(m["sequence"]),
                timestamp_ns=int(m["timestamp_ns"]),
                mode=RobotMode(mode) if mode in RobotMode._value2member_map_ else mode,
                fault_code=int(m["fault_code"]),
                job_id=int(m["job_id"]),
                q=vecs[0],
                qd=vecs[1],
                tau=vecs[2],
                items=items,
                held_item=int(m.get("held_item", -1)),
            )
        except (KeyError, TypeError, ValueError) as e:
            raise ProtocolError(f"bad state map: {e}") from e


@dataclass
class Reply:
    id: Optional[int]
    code: int  # an ErrorCode, or a plain int for codes newer than this client
    message: str = ""
    result: Dict[str, Any] = field(default_factory=dict)
    schema_version: int = SCHEMA_VERSION

    @property
    def ok(self) -> bool:
        return self.code == ErrorCode.OK

    @property
    def code_name(self) -> str:
        return self.code.name if isinstance(self.code, ErrorCode) else f"UNKNOWN({self.code})"


def encode_request(request_id: int, cmd: str, args: Optional[Mapping[str, Any]] = None,
                   schema_version: int = SCHEMA_VERSION) -> bytes:
    if not 0 <= request_id < 2**64:
        raise ValueError("request id must fit in uint64")
    msg: Dict[str, Any] = {"schema_version": schema_version, "id": request_id, "cmd": cmd}
    if args is not None:
        msg["args"] = dict(args)
    return msgpack.packb(msg, use_bin_type=True)


def decode_reply(data: bytes) -> Reply:
    try:
        m = msgpack.unpackb(data, raw=False, strict_map_key=False)
    except Exception as e:  # msgpack raises several exception types
        raise ProtocolError(f"reply is not msgpack: {e}") from e
    if not isinstance(m, dict) or "code" not in m:
        raise ProtocolError("reply must be a map with a 'code'")
    code = m["code"]
    result = m.get("result") or {}
    if not isinstance(result, dict):
        raise ProtocolError("reply.result must be a map")
    return Reply(
        id=m.get("id"),
        code=ErrorCode(code) if code in ErrorCode._value2member_map_ else int(code),
        message=m.get("message", ""),
        result=result,
        schema_version=m.get("schema_version", 0),
    )


def decode_state(data: bytes) -> RobotState:
    try:
        m = msgpack.unpackb(data, raw=False, strict_map_key=False)
    except Exception as e:
        raise ProtocolError(f"state is not msgpack: {e}") from e
    if not isinstance(m, dict) or m.get("type") != "state" or "state" not in m:
        raise ProtocolError("not a state message")
    return RobotState.from_map(m["state"])
