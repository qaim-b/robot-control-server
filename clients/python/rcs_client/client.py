"""Synchronous Python client for the robot-control-server API.

    from rcs_client import RcsClient

    with RcsClient("tcp://localhost:5555") as robot:
        job = robot.move_j([0, -1.57, 1.57, -1.57, -1.57, 0], speed_scale=0.3)
        for state in robot.subscribe_state():
            print(state.mode.name, state.q)

Retries are idempotent: on a timeout the client re-sends the *same bytes with the same request
id*, and the server answers a retry from its reply cache instead of executing it again. The
client's ZeroMQ routing id is part of the server's idempotency key, so it is fixed for the life
of the RcsClient object (and can be passed in to survive a process restart deliberately).
"""
from __future__ import annotations

import math
import time
import uuid
from typing import Any, Iterator, Mapping, Optional, Sequence

import zmq

from .protocol import (
    ErrorCode,
    ProtocolError,
    Reply,
    RobotState,
    decode_reply,
    decode_state,
    encode_request,
)


class RcsError(Exception):
    """The server answered with a non-OK code."""

    def __init__(self, reply: Reply):
        super().__init__(f"{reply.code_name}: {reply.message}")
        self.reply = reply
        self.code = reply.code
        self.message = reply.message


class RcsTimeout(TimeoutError):
    """No reply after all attempts."""


class RcsClient:
    def __init__(
        self,
        endpoint: str = "tcp://localhost:5555",
        state_endpoint: str = "tcp://localhost:5556",
        *,
        timeout: float = 1.0,
        retries: int = 2,
        routing_id: Optional[bytes] = None,
        context: Optional[zmq.Context] = None,
    ):
        self.endpoint = endpoint
        self.state_endpoint = state_endpoint
        self.timeout = timeout
        self.retries = retries
        self.routing_id = routing_id or b"rcs-py-" + uuid.uuid4().hex[:16].encode()
        self._ctx = context or zmq.Context.instance()
        self._sock = self._ctx.socket(zmq.DEALER)
        self._sock.setsockopt(zmq.ROUTING_ID, self.routing_id)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.connect(endpoint)
        self._next_id = 1
        self.attempts_sent = 0
        self.stale_replies = 0

    # ---- lifecycle -------------------------------------------------------------------------
    def close(self) -> None:
        self._sock.close(linger=0)

    def __enter__(self) -> "RcsClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ---- raw calls -------------------------------------------------------------------------
    def next_id(self) -> int:
        rid = self._next_id
        self._next_id += 1
        return rid

    def call(
        self,
        cmd: str,
        args: Optional[Mapping[str, Any]] = None,
        *,
        request_id: Optional[int] = None,
        timeout: Optional[float] = None,
        retries: Optional[int] = None,
    ) -> Reply:
        """Send one command and return the Reply (whatever its code)."""
        rid = self.next_id() if request_id is None else request_id
        return self.call_raw(encode_request(rid, cmd, args), rid, timeout=timeout, retries=retries)

    def call_raw(
        self,
        payload: bytes,
        expect_id: Optional[int],
        *,
        timeout: Optional[float] = None,
        retries: Optional[int] = None,
    ) -> Reply:
        """Send pre-encoded bytes; wait for the reply with ``expect_id`` (None: first reply)."""
        timeout = self.timeout if timeout is None else timeout
        attempts = 1 + (self.retries if retries is None else retries)
        for _ in range(attempts):
            self._sock.send(payload)  # same bytes, same id on every attempt
            self.attempts_sent += 1
            deadline = time.monotonic() + timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not self._sock.poll(max(1, math.ceil(remaining * 1000))):
                    break
                frames = self._sock.recv_multipart()
                try:
                    reply = decode_reply(frames[-1])
                except ProtocolError:
                    self.stale_replies += 1
                    continue
                # A reply without an id means the server could not read ours: it is ours.
                if expect_id is None or reply.id is None or reply.id == expect_id:
                    return reply
                self.stale_replies += 1  # late reply to an earlier request
        raise RcsTimeout(f"no reply from {self.endpoint} after {attempts} attempt(s) of {timeout} s")

    def _ok(self, cmd: str, args: Optional[Mapping[str, Any]] = None) -> Reply:
        reply = self.call(cmd, args)
        if not reply.ok:
            raise RcsError(reply)
        return reply

    # ---- typed commands (raise RcsError on a non-OK reply) ---------------------------------
    def ping(self) -> int:
        """Round trip to the server; returns the server's monotonic time in ns."""
        return int(self._ok("Ping").result["server_time_ns"])

    def get_state(self) -> RobotState:
        return RobotState.from_map(self._ok("GetState").result["state"])

    def move_j(self, q: Sequence[float], speed_scale: float = 0.5) -> int:
        """Joint move; returns the job id."""
        args = {"q": [float(x) for x in q], "speed_scale": float(speed_scale)}
        return int(self._ok("MoveJ", args).result["job_id"])

    def move_l(
        self,
        position: Sequence[float],
        orientation: Sequence[float] = (1.0, 0.0, 0.0, 0.0),
        speed_scale: float = 0.5,
    ) -> int:
        """Linear move to a tool pose (position [m], unit quaternion w, x, y, z)."""
        pose = {"position": [float(x) for x in position],
                "orientation": [float(x) for x in orientation]}
        return int(self._ok("MoveL", {"pose": pose, "speed_scale": float(speed_scale)})
                   .result["job_id"])

    def pick_place(self, box_id: int) -> int:
        return int(self._ok("PickPlace", {"box_id": int(box_id)}).result["job_id"])

    def run_job(self, box_ids: Sequence[int]) -> int:
        return int(self._ok("RunJob", {"box_ids": [int(b) for b in box_ids]}).result["job_id"])

    def stop(self) -> None:
        self._ok("Stop")

    def estop(self) -> None:
        self._ok("EStop")

    def reset(self) -> None:
        self._ok("Reset")

    def set_payload(self, mass: float, com: Sequence[float] = (0.0, 0.0, 0.0)) -> None:
        self._ok("SetPayload", {"mass": float(mass), "com": [float(x) for x in com]})

    # ---- state stream ----------------------------------------------------------------------
    def subscribe_state(
        self,
        endpoint: Optional[str] = None,
        *,
        conflate: bool = True,
        timeout: Optional[float] = 2.0,
    ) -> Iterator[RobotState]:
        """Yield RobotState messages from the server's PUB socket, forever.

        With ``conflate`` (default) ZeroMQ keeps only the newest message, so a slow consumer
        always gets the latest state rather than a backlog. Raises RcsTimeout if no message
        arrives for ``timeout`` seconds (None: wait forever). The SUB socket is closed when the
        generator is closed or garbage-collected.
        """
        sub = self._ctx.socket(zmq.SUB)
        try:
            sub.setsockopt(zmq.LINGER, 0)
            if conflate:
                sub.setsockopt(zmq.CONFLATE, 1)  # must be set before connect
            sub.setsockopt(zmq.SUBSCRIBE, b"")
            sub.connect(endpoint or self.state_endpoint)
            while True:
                if timeout is not None and not sub.poll(int(timeout * 1000)):
                    raise RcsTimeout(f"no state message for {timeout} s")
                try:
                    yield decode_state(sub.recv())
                except ProtocolError:
                    continue
        finally:
            sub.close(linger=0)


__all__ = ["RcsClient", "RcsError", "RcsTimeout", "ErrorCode"]
