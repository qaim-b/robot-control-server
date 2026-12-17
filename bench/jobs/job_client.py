#!/usr/bin/env python3
"""Run one job on rcs_server over the ZeroMQ API and watch it to the end (M5).

The client a job needs: it pings every --ping-ms (the motion watchdog's heartbeat), sends
RunJob (or PickPlace), follows the state stream, and prints one JSON object with what it saw:

  job_id, outcome ("done" when the job ran and the arm is back in IDLE; "timeout"; "fault";
  "estop"), the state modes it went through, the client-side command-to-first-motion time
  (RunJob sent -> first state sample in MOVING for this job, both on CLOCK_MONOTONIC: client and
  server share the kernel), the job's duration as the stream saw it, and the item poses at the
  end (when the server has a scene).

--estop-after S sends EStop S seconds after the job starts moving, waits for the arm to stop,
then (--reset) sends Reset and waits for IDLE, recording how long each step took.

Usage (inside the dev container, server already running):
  bench/jobs/job_client.py --items all --timeout 120
"""
import argparse
import json
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "clients", "python"))
from rcs_client.client import RcsClient, RcsError  # noqa: E402
from rcs_client.protocol import RobotMode  # noqa: E402


def mode_name(m):
    return m.name.lower() if isinstance(m, RobotMode) else str(m)


class Pinger(threading.Thread):
    """Heartbeat: one Ping every period on its own socket."""

    def __init__(self, router, period_s):
        super().__init__(daemon=True)
        self.client = RcsClient(router, timeout=0.5, retries=1)
        self.period_s = period_s
        self.stop_flag = threading.Event()
        self.sent = 0
        self.failed = 0

    def run(self):
        next_t = time.monotonic()
        while not self.stop_flag.is_set():
            try:
                self.client.ping()
                self.sent += 1
            except Exception:  # noqa: BLE001 - count and go on
                self.failed += 1
            next_t += self.period_s
            delay = next_t - time.monotonic()
            if delay > 0:
                self.stop_flag.wait(delay)
            else:
                next_t = time.monotonic()

    def stop(self):
        self.stop_flag.set()
        self.join(timeout=2)
        self.client.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--router", default="tcp://127.0.0.1:5555")
    ap.add_argument("--pub", default="tcp://127.0.0.1:5556")
    ap.add_argument("--items", default="all", help="'all', or comma-separated item indices")
    ap.add_argument("--num-items", type=int, default=8, help="kitchen size for --items all")
    ap.add_argument("--timeout", type=float, default=180.0, help="s for the whole job")
    ap.add_argument("--ping-ms", type=float, default=20.0, help="heartbeat period, 0 = none")
    ap.add_argument("--estop-after", type=float, default=None)
    ap.add_argument("--stop-after", type=float, default=None)
    ap.add_argument("--reset", action="store_true", help="Reset after the EStop")
    ap.add_argument("--out", default=None, help="also write the JSON here")
    args = ap.parse_args()

    items = (
        list(range(args.num_items))
        if args.items == "all"
        else [int(x) for x in args.items.split(",") if x != ""]
    )
    client = RcsClient(args.router, args.pub, timeout=2.0, retries=2)
    pinger = Pinger(args.router, args.ping_ms / 1e3) if args.ping_ms > 0 else None
    result = {"items": items, "outcome": "timeout", "modes": [], "client_pings": 0}

    stream = client.subscribe_state(conflate=False, timeout=5.0)
    first = next(stream)  # the stream is up before the job is sent
    result["initial_mode"] = mode_name(first.mode)
    if pinger:
        pinger.start()
        time.sleep(0.1)

    t_send = time.monotonic_ns()
    try:
        job_id = client.run_job(items) if len(items) != 1 else client.pick_place(items[0])
    except RcsError as e:
        result.update(outcome="refused", error=str(e))
        print(json.dumps(result))
        return 2
    t_reply = time.monotonic_ns()
    result["job_id"] = job_id
    result["reply_s"] = (t_reply - t_send) * 1e-9

    seen_job = False
    t_moving = None
    t_end = None
    estop_sent = None
    last_mode = None
    deadline = time.monotonic() + args.timeout
    last = first
    try:
        for s in stream:
            last = s
            name = mode_name(s.mode)
            if name != last_mode:
                result["modes"].append(name)
                last_mode = name
            if s.job_id == job_id:
                seen_job = True
                if t_moving is None and s.mode == RobotMode.MOVING:
                    t_moving = s.timestamp_ns
                    result["client_command_to_first_motion_s"] = (t_moving - t_send) * 1e-9
            if t_moving is not None and estop_sent is None:
                after = args.estop_after if args.estop_after is not None else args.stop_after
                if after is not None and (s.timestamp_ns - t_moving) * 1e-9 >= after:
                    estop_sent = s.timestamp_ns
                    if args.estop_after is not None:
                        client.estop()
                    else:
                        client.stop()
                    result["stop_sent_at_s"] = (estop_sent - t_moving) * 1e-9
                    result["stop_kind"] = "estop" if args.estop_after is not None else "stop"
            if s.mode == RobotMode.FAULT:
                result["outcome"] = "fault"
                result["fault_code"] = s.fault_code
                break
            if estop_sent is not None:
                still = max(abs(v) for v in s.qd) < 0.01
                if s.mode == RobotMode.ESTOP and still and "estop_still_s" not in result:
                    result["estop_still_s"] = (s.timestamp_ns - estop_sent) * 1e-9
                    if not args.reset:
                        result["outcome"] = "estop"
                        break
                    client.reset()
                    result["reset_sent"] = True
                if s.mode == RobotMode.IDLE and ("estop_still_s" in result or args.stop_after):
                    result["outcome"] = "stopped_and_idle"
                    result["idle_after_stop_s"] = (s.timestamp_ns - estop_sent) * 1e-9
                    break
            elif seen_job and s.job_id == 0 and s.mode == RobotMode.IDLE:
                t_end = s.timestamp_ns
                result["outcome"] = "done"
                break
            if time.monotonic() > deadline:
                break
    finally:
        if pinger:
            pinger.stop()
            result["client_pings"] = pinger.sent
            result["client_ping_failures"] = pinger.failed
    if t_moving is not None and t_end is not None:
        result["stream_job_s"] = (t_end - t_moving) * 1e-9
    result["final_mode"] = mode_name(last.mode)
    result["held_item"] = last.held_item
    result["item_poses"] = [list(p) for p in last.items]
    text = json.dumps(result)
    print(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text + "\n")
    return 0 if result["outcome"] in ("done", "stopped_and_idle", "estop") else 1


if __name__ == "__main__":
    sys.exit(main())
