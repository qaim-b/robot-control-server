#!/usr/bin/env python3
"""End-to-end test of rcs_bridge with real processes: rcs_api_demo (the API on the stub robot),
rcs_bridge, and WebSocket viewers written here (raw sockets, no WebSocket library).

Run by ctest (src/bridge/CMakeLists.txt):
    bridge_e2e.py --check e2e|slow_viewer --bridge PATH --api-demo PATH [--report FILE]

e2e          The demo script: hello; a strictly increasing state stream with 7 poses; send_job
             -> ack + status moving; busy; emergency stop -> ack + stop event + status estop
             + the arm holding still; rejected commands in estop; reset -> idle; stop; error
             answers (malformed, unknown_command, invalid_argument, binary); ping/pong; a second
             viewer; a refused origin; /metrics; a viewer's clean close; SIGTERM -> every viewer
             gets Close 1001 and both processes exit 0.
slow_viewer  One viewer stops reading (small receive buffer) while another reads normally. The
             fast one must keep getting states at the stream rate; the slow one must cost only
             dropped frames (rcs_bridge_frames_dropped_total > 0), not a disconnect, and get
             fresh states once it reads again.

Both processes listen on ephemeral ports (they print them), so the test can run in parallel
with others. Under the tsan preset a binary can die before main() (see
scripts/tsan_launcher.sh); that start-up failure, and only that, is retried here.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import re
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
HOME_Q = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]


class CheckError(Exception):
    pass


def check(cond: bool, msg: str) -> None:
    if not cond:
        raise CheckError(msg)


# --- processes ------------------------------------------------------------------------------

class Proc:
    """A child process whose first stdout lines announce its endpoints."""

    def __init__(self, name: str, cmd: list[str], lines: int):
        self.name = name
        retries = int(os.environ.get("RCS_TSAN_STARTUP_RETRIES", "40"))
        for attempt in range(1, retries + 1):
            self.err = tempfile.TemporaryFile()
            self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=self.err, text=True)
            first = self.p.stdout.readline()
            if first:
                self.lines = [first.strip()]
                for _ in range(lines - 1):
                    self.lines.append(self.p.stdout.readline().strip())
                return
            self.p.wait()
            err = self.stderr()
            tsan_startup = ("ThreadSanitizer: CHECK failed: tsan_platform_linux.cpp" in err
                            or (self.p.returncode == -signal.SIGSEGV and not err))
            if not tsan_startup or attempt == retries:
                raise CheckError(f"{name} did not start (rc {self.p.returncode}): {err}")

    def stderr(self) -> str:
        self.err.seek(0)
        return self.err.read().decode(errors="replace")

    def value(self, key: str) -> str:
        for line in self.lines:
            if line.startswith(key + " "):
                return line.split(" ", 1)[1]
        raise CheckError(f"{self.name}: no '{key}' line in {self.lines}")

    def stop(self, timeout: float = 20.0) -> tuple[int, str]:
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGTERM)
        try:
            out, _ = self.p.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            self.p.kill()
            out, _ = self.p.communicate()
            raise CheckError(f"{self.name} did not exit within {timeout} s of SIGTERM")
        return self.p.returncode, out

    def kill(self) -> None:
        if self.p.poll() is None:
            self.p.kill()
            self.p.wait()


# --- a minimal WebSocket client ---------------------------------------------------------------

class Viewer:
    def __init__(self, port: int, origin: str = "http://localhost:5173",
                 rcvbuf: int | None = None, name: str = "viewer"):
        self.name = name
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if rcvbuf is not None:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
        self.sock.connect(("127.0.0.1", port))
        self.buf = b""
        self.pending: list[dict] = []   # acks, errors, events read but not yet taken by wait()
        self.states: list[dict] = []    # every state message, in order
        self.statuses: list[dict] = []  # every status message, in order (see wait_status)
        self.closed_code: int | None = None
        self.pongs: list[bytes] = []
        self.eof = False
        self.origin = origin

    # handshake
    def handshake(self) -> tuple[int, str]:
        key = base64.b64encode(os.urandom(16)).decode()
        req = ("GET /live HTTP/1.1\r\nHost: 127.0.0.1\r\nUpgrade: websocket\r\n"
               "Connection: Upgrade\r\n"
               f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n"
               f"Origin: {self.origin}\r\n\r\n")
        self.sock.sendall(req.encode())
        deadline = time.monotonic() + 5
        while b"\r\n\r\n" not in self.buf:
            self._fill(deadline)
            if self.eof:
                break
        head, _, self.buf = self.buf.partition(b"\r\n\r\n")
        text = head.decode(errors="replace")
        status = int(text.split(" ", 2)[1]) if text else 0
        if status == 101:
            want = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()
            check(f"Sec-WebSocket-Accept: {want}" in text, f"bad accept key in:\n{text}")
        return status, text

    def open(self) -> dict:
        status, text = self.handshake()
        check(status == 101, f"{self.name}: handshake answered {status}:\n{text}")
        hello = self.next_message(5)
        check(hello is not None and hello.get("type") == "hello",
              f"{self.name}: first message is not hello: {hello}")
        return hello

    # frames
    def send_frame(self, opcode: int, payload: bytes) -> None:
        mask = os.urandom(4)
        n = len(payload)
        if n < 126:
            head = struct.pack("!BB", 0x80 | opcode, 0x80 | n)
        elif n < 65536:
            head = struct.pack("!BBH", 0x80 | opcode, 0x80 | 126, n)
        else:
            head = struct.pack("!BBQ", 0x80 | opcode, 0x80 | 127, n)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(head + mask + masked)

    def send_json(self, obj: dict) -> None:
        self.send_frame(0x1, json.dumps(obj).encode())

    def command(self, id_: str, cmd: str, args: dict | None = None) -> None:
        msg = {"type": "command", "id": id_, "cmd": cmd}
        if args is not None:
            msg["args"] = args
        self.send_json(msg)

    def close(self, code: int = 1000) -> None:
        self.send_frame(0x8, struct.pack("!H", code))

    def _fill(self, deadline: float) -> None:
        left = deadline - time.monotonic()
        if left <= 0:
            return
        r, _, _ = select.select([self.sock], [], [], left)
        if not r:
            return
        data = self.sock.recv(65536)
        if not data:
            self.eof = True
        self.buf += data

    def _frame(self, deadline: float) -> tuple[int, bytes] | None:
        while True:
            if len(self.buf) >= 2:
                b0, b1 = self.buf[0], self.buf[1]
                check(b1 & 0x80 == 0, "server frame is masked")
                check(b0 & 0x80 != 0, "server sent a fragmented message (unexpected)")
                n = b1 & 0x7F
                off = 2
                if n == 126:
                    if len(self.buf) >= 4:
                        n = struct.unpack("!H", self.buf[2:4])[0]
                    off = 4
                elif n == 127:
                    if len(self.buf) >= 10:
                        n = struct.unpack("!Q", self.buf[2:10])[0]
                    off = 10
                if len(self.buf) >= off and len(self.buf) >= off + n:
                    payload = self.buf[off:off + n]
                    self.buf = self.buf[off + n:]
                    return b0 & 0x0F, payload
            if self.eof or time.monotonic() >= deadline:
                return None
            self._fill(deadline)

    def next_message(self, timeout: float) -> dict | None:
        """The next text message (parsed); handles pong/close. None on timeout, EOF or close."""
        if self.pending:
            return self.pending.pop(0)
        return self._read_one(time.monotonic() + timeout)

    def _read_one(self, deadline: float) -> dict | None:
        while True:
            f = self._frame(deadline)
            if f is None:
                return None
            op, payload = f
            if op == 0x1:
                msg = json.loads(payload.decode())
                if msg.get("type") == "state":
                    self.states.append(msg)
                elif msg.get("type") == "status":
                    self.statuses.append(msg)
                return msg
            if op == 0xA:
                self.pongs.append(payload)
                continue
            if op == 0x8:
                self.closed_code = struct.unpack("!H", payload[:2])[0] if len(payload) >= 2 else 1005
                return None
            raise CheckError(f"{self.name}: unexpected opcode {op}")

    def _file(self, m: dict) -> None:
        # States and statuses have their own lists; the rest waits for wait().
        if m.get("type") not in ("state", "status"):
            self.pending.append(m)

    def wait(self, pred, timeout: float = 5.0, what: str = "message") -> dict:
        """The first ack/error/event/hello (pending or new) matching pred."""
        for i, m in enumerate(self.pending):
            if pred(m):
                return self.pending.pop(i)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            m = self._read_one(deadline)
            if m is None:
                if self.closed_code is not None or self.eof:
                    break
                continue
            if pred(m) and m.get("type") not in ("state", "status"):
                return m
            self._file(m)
        raise CheckError(f"{self.name}: no {what} within {timeout} s; pending: "
                         f"{self.pending[-5:]}")

    def mark(self) -> int:
        """Where the next wait_status() starts looking (call it before sending a command)."""
        return len(self.statuses)

    def wait_status(self, state: str, since: int, timeout: float = 5.0) -> dict:
        """The first status with this state received at or after mark `since`."""
        deadline = time.monotonic() + timeout
        while True:
            for s in self.statuses[since:]:
                if s.get("state") == state:
                    return s
            since = max(since, len(self.statuses))
            if time.monotonic() >= deadline:
                break
            m = self._read_one(deadline)
            if m is None:
                if self.closed_code is not None or self.eof:
                    break
                continue
            self._file(m)
        raise CheckError(f"{self.name}: no status '{state}' within {timeout} s; last: "
                         f"{self.statuses[-1] if self.statuses else None}")

    def wait_eof(self, timeout: float) -> bool:
        """After a close: reads (and discards) until the server's FIN."""
        deadline = time.monotonic() + timeout
        while not self.eof and time.monotonic() < deadline:
            self.buf = b""
            self._fill(deadline)
        return self.eof

    def answer(self, id_: str, timeout: float = 5.0) -> dict:
        return self.wait(lambda m: m.get("type") in ("ack", "error") and m.get("id") == id_,
                         timeout, f"answer to {id_}")

    def read_for(self, seconds: float) -> None:
        """Reads (and files) everything for a while."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            m = self._read_one(deadline)
            if m is None:
                if self.closed_code is not None or self.eof:
                    return
                continue
            self._file(m)


def check_state_stream(states: list[dict], who: str) -> None:
    check(len(states) > 1, f"{who}: fewer than 2 states")
    for a, b in zip(states, states[1:]):
        check(b["seq"] > a["seq"], f"{who}: seq not increasing: {a['seq']} then {b['seq']}")
        check(b["t"] > a["t"], f"{who}: t not increasing: {a['t']} then {b['t']}")
    for s in states:
        check(len(s["poses"]) == 49, f"{who}: poses has {len(s['poses'])} numbers")
        check(len(s["tool"]) == 3, f"{who}: tool is not 3 numbers")
        for ch in ("q", "qd", "tau"):
            check(len(s["ch"][ch]) == 6, f"{who}: ch.{ch} is not 6 numbers")
        for b in range(7):
            q = s["poses"][7 * b + 3:7 * b + 7]
            norm = sum(x * x for x in q) ** 0.5
            check(abs(norm - 1) < 1e-5, f"{who}: body {b} quaternion norm {norm}")


# --- /metrics ---------------------------------------------------------------------------------

SAMPLE = re.compile(r'^([a-zA-Z_:][a-zA-Z0-9_:]*)(\{[^}]*\})? (\S+)$')


def scrape(url: str) -> dict[str, float]:
    with urllib.request.urlopen(url, timeout=5) as r:
        text = r.read().decode()
    out: dict[str, float] = {}
    for line in text.splitlines():
        if line.startswith("#") or not line:
            continue
        m = SAMPLE.match(line)
        check(m is not None, f"bad metrics line: {line!r}")
        out[m.group(1) + (m.group(2) or "")] = float(m.group(3))
    return out


# --- the checks -------------------------------------------------------------------------------

def start_stack(args, task_seconds: float, extra_bridge: list[str]) -> tuple[Proc, Proc]:
    demo = Proc("rcs_api_demo", [args.api_demo, "--router", "tcp://127.0.0.1:*", "--pub",
                                 "tcp://127.0.0.1:*", "--task-seconds", str(task_seconds)], 2)
    try:
        bridge = Proc("rcs_bridge", [args.bridge, "--api", demo.value("ROUTER"), "--state",
                                     demo.value("PUB"), "--host", "127.0.0.1", "--port", "0",
                                     "--metrics-host", "127.0.0.1", "--metrics-port", "0",
                                     "--backend", "stub robot (rcs_api_demo)", *extra_bridge], 2)
    except Exception:
        demo.kill()
        raise
    return demo, bridge


def ws_port(bridge: Proc) -> int:
    return int(bridge.value("WS").rsplit(":", 1)[1])


def check_e2e(args, report: list[str]) -> None:
    demo, bridge = start_stack(args, 30.0, [])
    try:
        port = ws_port(bridge)
        metrics_url = bridge.value("METRICS")
        a = Viewer(port, name="viewer A")
        hello = a.open()
        check(hello["protocol"] == "amc-live" and hello["version"] == 1, f"hello: {hello}")
        check(hello["source"] == "bridge", "hello.source")
        check(len(hello["bodies"]) == 7 and hello["bodies"][6] == "suction_tool", "hello.bodies")
        check(hello["tool"] is True, "hello.tool")
        check([c["id"] for c in hello["channels"]] == ["q", "qd", "tau"], "hello.channels")
        check("box_03" in hello["items"], "hello.items")
        check(sorted(hello["commands"]) == ["estop", "reset", "send_job", "stop"],
              "hello.commands")
        a.wait_status("idle", 0)

        # The stream.
        n0 = len(a.states)
        t0 = time.monotonic()
        a.read_for(2.0)
        rate = (len(a.states) - n0) / (time.monotonic() - t0)
        check_state_stream(a.states, "viewer A")
        check(rate > 40, f"state rate {rate:.1f}/s (stream 60 Hz)")
        report.append(f"state stream: {len(a.states) - n0} states in 2 s ({rate:.1f}/s), "
                      f"seq and t strictly increasing, 49 pose numbers each")
        home = a.states[-1]["ch"]["q"]
        check(max(abs(x - y) for x, y in zip(home, HOME_Q)) < 1e-3, f"not at home: {home}")

        # A job.
        mark = a.mark()
        a.command("c1", "send_job", {"item": "box_03"})
        ack = a.answer("c1")
        check(ack["type"] == "ack" and ack["cmd"] == "send_job", f"send_job: {ack}")
        job = ack["job"]
        check(re.fullmatch(r"J\d+", job) is not None, f"job id {job}")
        st = a.wait_status("moving", mark)
        check(st["job"]["id"] == job and st["job"]["item"] == "box_03", f"status job: {st}")
        a.command("c2", "send_job", {"item": "box_04"})
        busy = a.answer("c2")
        check(busy["type"] == "error" and busy["code"] == "busy", f"second job: {busy}")
        a.read_for(0.5)
        moved = max(abs(x - y) for x, y in zip(a.states[-1]["ch"]["q"], home))
        check(moved > 1e-3, f"arm did not move ({moved} rad)")
        report.append(f"send_job box_03 -> ack {job}, status moving, second job busy; "
                      f"q moved {moved:.3f} rad in 0.5 s")

        # Emergency stop.
        mark = a.mark()
        t_send = time.monotonic()
        a.command("c3", "estop")
        ack = a.answer("c3")
        latency_ms = (time.monotonic() - t_send) * 1e3
        check(ack["type"] == "ack" and ack["cmd"] == "estop", f"estop: {ack}")
        ev = a.wait(lambda m: m["type"] == "event", 2, "stop event")
        check(ev["kind"] == "stop" and ev["label"] == "Emergency stop", f"event: {ev}")
        a.wait_status("estop", mark, 2)
        n = len(a.states)
        a.read_for(0.3)
        after = a.states[n:]
        check(len(after) > 5, "no states after the estop")
        still = all(abs(v) == 0.0 for s in after for v in s["ch"]["qd"])
        check(still, "qd not zero after the estop")
        q_hold = after[-1]["ch"]["q"]
        check(all(s["ch"]["q"] == q_hold for s in after), "q changed after the estop")
        report.append(f"estop -> ack in {latency_ms:.1f} ms (viewer round trip), event "
                      f"'Emergency stop' at t={ev['t']}, status estop, qd = 0 and q constant "
                      f"over {len(after)} states")

        for id_, cmd, args_ in (("c4", "send_job", {"item": "box_00"}), ("c5", "stop", None)):
            a.command(id_, cmd, args_)
            e = a.answer(id_)
            check(e["type"] == "error" and e["code"] == "rejected", f"{cmd} in estop: {e}")
        mark = a.mark()
        a.command("c6", "reset")
        ack = a.answer("c6")
        check(ack["type"] == "ack", f"reset: {ack}")
        a.wait_status("idle", mark)
        report.append("send_job and stop in estop -> rejected; reset -> ack, status idle")

        # Stop (the gentle one).
        mark = a.mark()
        a.command("c7", "send_job", {"item": "box_05"})
        check(a.answer("c7")["type"] == "ack", "send_job after reset")
        a.wait_status("moving", mark)
        mark = a.mark()
        a.command("c8", "stop")
        ack = a.answer("c8")
        check(ack["type"] == "ack", f"stop: {ack}")
        ev = a.wait(lambda m: m["type"] == "event", 2, "stop event")
        check(ev["label"] == "Stop", f"stop event: {ev}")
        a.wait_status("idle", mark)
        report.append("send_job box_05 then stop -> ack, event 'Stop', status idle")

        # Errors.
        a.send_frame(0x1, b"{")
        e = a.wait(lambda m: m["type"] == "error", 2, "malformed")
        check(e["code"] == "malformed" and e["id"] is None, f"malformed: {e}")
        a.command("c9", "dance")
        check(a.answer("c9")["code"] == "unknown_command", "unknown command")
        a.command("c10", "send_job", {"item": "box_99"})
        check(a.answer("c10")["code"] == "invalid_argument", "unknown item")
        a.send_frame(0x2, b"\x00\x01")
        e = a.wait(lambda m: m["type"] == "error", 2, "binary")
        check(e["code"] == "malformed", f"binary: {e}")
        a.send_frame(0x9, b"ping!")
        deadline = time.monotonic() + 2
        while not a.pongs and time.monotonic() < deadline:
            a.read_for(0.05)
        check(a.pongs == [b"ping!"], f"pongs: {a.pongs}")
        report.append("malformed, unknown_command, invalid_argument, binary -> errors; "
                      "ping -> pong")

        # A second viewer, a refused origin.
        b = Viewer(port, name="viewer B")
        b.open()
        b.wait_status("idle", 0)
        b.read_for(0.5)
        check_state_stream(b.states, "viewer B")
        evil = Viewer(port, origin="https://evil.example", name="evil")
        status, _ = evil.handshake()
        check(status == 403, f"foreign origin answered {status}")
        report.append(f"second viewer: hello, status, {len(b.states)} states in 0.5 s; "
                      f"origin https://evil.example -> 403")

        # Metrics.
        m = scrape(metrics_url)
        check(m.get("rcs_bridge_viewers") == 2, f"rcs_bridge_viewers {m.get('rcs_bridge_viewers')}")
        check(m.get('rcs_bridge_commands_total{cmd="estop",result="ack"}', 0) >= 1, "estop count")
        check(m.get('rcs_bridge_command_latency_seconds_count{cmd="estop"}', 0) >= 1,
              "estop latency count")
        check(m.get("rcs_bridge_handshakes_rejected_total", 0) >= 1, "rejected handshakes")
        check(m.get('rcs_bridge_frames_sent_total{class="stream"}', 0) > 0, "stream frames")
        check(m.get("rcs_bridge_api_states_received_total", 0) > 0, "states received")
        n_e = m['rcs_bridge_command_latency_seconds_count{cmd="estop"}']
        s_e = m.get('rcs_bridge_command_latency_seconds_sum{cmd="estop"}', float("nan"))
        report.append(f"bridge-side estop latency (viewer message read -> ack queued, through "
                      f"the API and back): mean {s_e / n_e * 1e3:.3f} ms over {n_e:.0f}")
        report.append(
            "metrics: viewers 2, frames_sent stream "
            f"{m['rcs_bridge_frames_sent_total{class=\"stream\"}']:.0f}, reliable "
            f"{m['rcs_bridge_frames_sent_total{class=\"reliable\"}']:.0f}, dropped "
            f"{m['rcs_bridge_frames_dropped_total']:.0f}, api states received "
            f"{m['rcs_bridge_api_states_received_total']:.0f}")

        # A viewer's clean close.
        b.close(1000)
        b.read_for(1.0)
        check(b.closed_code == 1000, f"close echo: {b.closed_code}")
        check(b.wait_eof(2.0), "no FIN after the close handshake")
        report.append("viewer B close 1000 -> echo 1000, then FIN")

        # Shutdown.
        rc, out = bridge.stop()
        a.read_for(1.0)
        check(a.closed_code == 1001, f"viewer A got close {a.closed_code} on SIGTERM")
        check(rc == 0, f"rcs_bridge exit code {rc}: {bridge.stderr()[-2000:]}")
        check("states_received" in out, f"no final stats line: {out!r}")
        report.append(f"SIGTERM -> viewer A close 1001, rcs_bridge exit 0 ({out.strip()})")
        rc, _ = demo.stop()
        check(rc == 0, f"rcs_api_demo exit code {rc}")
        check("WARNING: ThreadSanitizer" not in bridge.stderr(), "TSan report in rcs_bridge")
    finally:
        bridge.kill()
        demo.kill()


def check_slow_viewer(args, report: list[str]) -> None:
    demo, bridge = start_stack(args, 1.0, ["--sndbuf", "4096"])
    try:
        port = ws_port(bridge)
        metrics_url = bridge.value("METRICS")
        fast = Viewer(port, name="fast")
        fast.open()
        slow = Viewer(port, rcvbuf=4096, name="slow")
        slow.open()  # reads hello; from now on it reads nothing

        window = 3.0
        n0 = len(fast.states)
        t0 = time.monotonic()
        fast.read_for(window)
        elapsed = time.monotonic() - t0
        got = len(fast.states) - n0
        check_state_stream(fast.states, "fast viewer")
        expected = 60.0 * elapsed
        check(got >= 0.75 * expected,
              f"fast viewer got {got} states in {elapsed:.2f} s (expected ~{expected:.0f})")
        m = scrape(metrics_url)
        dropped = m.get("rcs_bridge_frames_dropped_total", 0)
        check(dropped > 0, "no frames dropped for the stalled viewer")
        check(m.get("rcs_bridge_viewers") == 2, "the stalled viewer was disconnected")
        check(m.get("rcs_bridge_viewers_disconnected_slow_total", 0) == 0, "slow disconnect")
        report.append(f"fast viewer: {got} states in {elapsed:.2f} s ({got / elapsed:.1f}/s) "
                      f"while the other viewer stalled; frames dropped for the stalled viewer: "
                      f"{dropped:.0f}; no disconnect")

        # The stalled viewer reads again: old frames first (what was in the socket buffers),
        # then the newest states, still strictly increasing.
        slow.read_for(1.0)
        check(len(slow.states) > 20, f"slow viewer got {len(slow.states)} states after resuming")
        check_state_stream(slow.states, "slow viewer")
        gaps = sum(1 for x, y in zip(slow.states, slow.states[1:]) if y["seq"] - x["seq"] > 10)
        report.append(f"stalled viewer resumed: {len(slow.states)} states, seq strictly "
                      f"increasing, {gaps} gap(s) where frames were skipped")
        check(gaps >= 1, "no gap in the stalled viewer's sequence")

        fast.close(1000)
        slow.close(1000)
        rc, _ = bridge.stop()
        check(rc == 0, f"rcs_bridge exit code {rc}")
        rc, _ = demo.stop()
        check(rc == 0, f"rcs_api_demo exit code {rc}")
    finally:
        bridge.kill()
        demo.kill()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", choices=("e2e", "slow_viewer"), required=True)
    ap.add_argument("--bridge", required=True)
    ap.add_argument("--api-demo", required=True)
    ap.add_argument("--report", help="also write the report to this file")
    args = ap.parse_args()
    report: list[str] = []
    try:
        (check_e2e if args.check == "e2e" else check_slow_viewer)(args, report)
    except CheckError as e:
        for line in report:
            print("ok   " + line)
        print(f"FAIL {e}", file=sys.stderr)
        return 1
    text = "".join(f"ok   {line}\n" for line in report) + f"PASS {args.check}\n"
    sys.stdout.write(text)
    if args.report:
        with open(args.report, "w", encoding="utf-8") as f:
            f.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
