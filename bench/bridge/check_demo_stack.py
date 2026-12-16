#!/usr/bin/env python3
"""Checks a running demo stack the way the browser reaches it: ws://localhost:8765.

    docker compose -f docker/compose.yml --profile demo up -d api-demo bridge
    python3 bench/bridge/check_demo_stack.py      # from the host or the container
    docker compose -f docker/compose.yml --profile demo stop bridge api-demo

Uses the raw-socket viewer of tests/bridge/bridge_e2e.py: hello, a second of states, send_job,
emergency stop (ack, event, status), reset, a /metrics scrape, a clean close. Output recorded in
docs/results/bridge/compose_demo.txt.
"""
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tests",
                                "bridge"))
import bridge_e2e as e  # noqa: E402

v = e.Viewer(8765, origin="http://localhost:5173", name="host viewer")
hello = v.open()
print("hello:", hello["server"], "| source", hello["source"], "|", len(hello["bodies"]), "bodies |",
      len(hello["items"]), "items | scene", hello["scene"]["bundle"])
st = v.wait_status("idle", 0)
v.read_for(1.0)
e.check_state_stream(v.states, "host viewer")
print(f"states in ~1 s: {len(v.states)}; last t={v.states[-1]['t']:.3f} seq={v.states[-1]['seq']}")
mark = v.mark()
v.command("c1", "send_job", {"item": "box_07"})
print("send_job ->", v.answer("c1"))
print("status ->", {k: v.wait_status("moving", mark)[k] for k in ("state", "job")})
v.read_for(1.0)
mark = v.mark()
t0 = time.monotonic()
v.command("c2", "estop")
a = v.answer("c2")
print(f"estop -> {a} in {(time.monotonic() - t0) * 1e3:.1f} ms")
print("event ->", v.wait(lambda m: m["type"] == "event", 2, "event"))
print("status ->", v.wait_status("estop", mark)["state"])
mark = v.mark()
v.command("c3", "reset")
print("reset ->", v.answer("c3"), "| status ->", v.wait_status("idle", mark)["state"])
with urllib.request.urlopen("http://localhost:9101/metrics", timeout=5) as r:
    text = r.read().decode()
for line in text.splitlines():
    if line.startswith(("rcs_bridge_viewers ", 'rcs_bridge_commands_total{cmd="estop"',
                        'rcs_bridge_command_latency_seconds_count{cmd="estop"}')):
        print("metrics:", line)
v.close(1000)
v.read_for(1.0)
print("close ->", v.closed_code)
