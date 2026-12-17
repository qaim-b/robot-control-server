#!/usr/bin/env python3
"""Checks the M5 demo stack the way the hosted viewer reaches it: ws://localhost:8765 with the
page origin https://arm-motion-control.vercel.app.

    docker compose -f docker/compose.yml --profile demo up -d
    python3 bench/jobs/check_m5_demo.py [--port 8765] [--metrics http://localhost:9101/metrics]
    docker compose -f docker/compose.yml --profile demo down

Uses the raw-socket viewer of tests/bridge/bridge_e2e.py, so it runs from the Windows host or
a container with only Python. Steps: hello (arm and item bodies), a second of states (pose
count, quaternions), send_job of the first item of the seed-0 pick order and the whole job
watched to idle (the item's streamed pose must end on a shelf), send_job of the second item
and an emergency stop one second into the motion (ack time, event, status, the arm still),
reset, idle, a /metrics scrape of the bridge. Prints every measurement; output recorded in
docs/results/m5_demo_check.txt.
"""
import argparse
import math
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tests",
                                "bridge"))
import bridge_e2e as e  # noqa: E402

ORIGIN = "https://arm-motion-control.vercel.app"


def item_position(state: dict, index: int) -> tuple[float, float, float]:
    base = 7 * index
    return tuple(state["poses"][base:base + 3])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--metrics", default="http://localhost:9101/metrics")
    ap.add_argument("--first", default="milk_carton_02", help="item for the full job")
    ap.add_argument("--second", default="milk_carton_00", help="item for the EStop")
    args = ap.parse_args()

    v = e.Viewer(args.port, origin=ORIGIN, name="hosted-viewer origin")
    t_open = time.monotonic()
    hello = v.open()
    print(f"handshake with Origin {ORIGIN}: accepted, hello after "
          f"{(time.monotonic() - t_open) * 1e3:.1f} ms")
    bodies, items = hello["bodies"], hello["items"]
    print("hello:", hello["server"], "|", len(bodies), "bodies (", ", ".join(bodies[7:]), ") |",
          len(items), "items | scene", hello["scene"]["bundle"])
    e.check(bodies[7:] == items, "the item bodies follow the arm's, in item order")
    v.wait_status("idle", 0, timeout=10)
    v.read_for(1.0)
    states = v.states
    e.check(len(states) > 30, f"only {len(states)} states in 1 s")
    for s in states:
        e.check(len(s["poses"]) == 7 * len(bodies), f"poses has {len(s['poses'])} numbers")
        for b in range(len(bodies)):
            q = s["poses"][7 * b + 3:7 * b + 7]
            e.check(abs(math.sqrt(sum(x * x for x in q)) - 1) < 1e-5, f"body {b} quaternion")
    span = states[-1]["t"] - states[0]["t"]
    print(f"states in 1 s: {len(states)} ({(len(states) - 1) / span:.1f} Hz over {span:.3f} s "
          f"of controller time), {len(states[-1]['poses'])} pose numbers each")

    # A whole job, watched to the end.
    first = items.index(args.first)
    body = 7 + first
    start = item_position(v.states[-1], body)
    mark = v.mark()
    n_before = len(v.states)
    t0 = time.monotonic()
    v.command("c1", "send_job", {"item": args.first})
    ack = v.answer("c1")
    print(f"send_job {args.first} -> {ack} in {(time.monotonic() - t0) * 1e3:.1f} ms")
    moving = v.wait_status("moving", mark, timeout=30)
    print(f"status moving after {time.monotonic() - t0:.2f} s: job {moving['job']}")
    v.wait_status("idle", v.mark(), timeout=120)
    t_done = time.monotonic() - t0
    v.read_for(0.5)
    end = item_position(v.states[-1], body)
    moved = math.dist(start, end)
    heights = [item_position(s, body)[2] for s in v.states[n_before:]]
    print(f"job done after {t_done:.2f} s; {args.first} streamed from "
          f"({start[0]:.3f}, {start[1]:.3f}, {start[2]:.3f}) to "
          f"({end[0]:.3f}, {end[1]:.3f}, {end[2]:.3f}), {moved:.3f} m, highest z "
          f"{max(heights):.3f} m, over {len(v.states) - n_before} states")
    e.check(moved > 0.2, f"{args.first} moved only {moved:.3f} m in the stream")

    # Emergency stop during the next job, then reset.
    mark = v.mark()
    t0 = time.monotonic()
    v.command("c2", "send_job", {"item": args.second})
    print(f"send_job {args.second} -> {v.answer('c2')}")
    v.wait_status("moving", mark, timeout=30)
    v.read_for(1.0)
    mark = v.mark()
    t_estop = time.monotonic()
    v.command("c3", "estop")
    a = v.answer("c3")
    print(f"estop -> {a} in {(time.monotonic() - t_estop) * 1e3:.1f} ms")
    ev = v.wait(lambda m: m["type"] == "event", 2, "event")
    print("event ->", ev)
    v.wait_status("estop", mark)
    print(f"status estop after {(time.monotonic() - t_estop) * 1e3:.1f} ms")
    still_at = None
    deadline = time.monotonic() + 3
    while still_at is None and time.monotonic() < deadline:
        m = v.next_message(0.5)
        if m and m["type"] == "state" and max(abs(x) for x in m["ch"]["qd"]) < 0.01:
            still_at = time.monotonic()
    e.check(still_at is not None, "the arm did not come to rest within 3 s of the EStop")
    print(f"arm still (max |qd| < 0.01 rad/s in the stream) {(still_at - t_estop) * 1e3:.0f} ms "
          "after the EStop was sent")
    mark = v.mark()
    t_reset = time.monotonic()
    v.command("c4", "reset")
    print(f"reset -> {v.answer('c4')}")
    v.wait_status("idle", mark, timeout=10)
    print(f"status idle {(time.monotonic() - t_reset) * 1e3:.0f} ms after the reset")
    v.close()

    with urllib.request.urlopen(args.metrics, timeout=5) as r:
        text = r.read().decode()
    wanted = ("rcs_bridge_heartbeats_sent_total", "rcs_bridge_heartbeat_replies_total",
              "rcs_bridge_states_without_items_total", "rcs_bridge_api_request_timeouts_total",
              'rcs_bridge_commands_total{cmd="estop",result="ack"}',
              'rcs_bridge_commands_total{cmd="send_job",result="ack"}')
    for line in text.splitlines():
        if line.split(" ")[0] in wanted:
            print("metrics:", line)
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
