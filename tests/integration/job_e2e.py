#!/usr/bin/env python3
"""Integration test of the job pipeline (M5) with real processes: rcs_plant (the MuJoCo kitchen),
rcs_server with the compose configuration (docker/rcs_server.conf: --driver shm, the planner,
computed-torque tracking, the ZeroMQ API) and the Python client.

Run by ctest (tests/integration/CMakeLists.txt):
    job_e2e.py --server PATH --plant PATH --repo DIR [--launcher PART ...]

1. Starts rcs_plant on a private shared-memory name and rcs_server --config
   docker/rcs_server.conf on it, with the API on ephemeral loopback ports, SCHED_OTHER, no
   mlockall and the overrun fault off (this test checks the pipeline on any machine; RT timing is
   measured by bench/jobs on the release build).
2. PickPlace of the first item of the server's pick order, pinging every 20 ms: the job must
   reach MOVING, end in IDLE with the job done, 11 motions in its report, the item off the
   counter and on the shelf where the planner put it (within 1 cm), nothing on the cup.
3. PickPlace of the next item, EStop 0.3 s into the motion: ESTOP at once, the arm still within
   2 s, the job aborted; Reset -> IDLE.
4. PickPlace of the third item, and the client stops pinging 0.3 s into the motion: the job
   ends within 5 s without FAULT or ESTOP, the arm still and IDLE, the job aborted, and the
   server's metrics count one heartbeat loss and one controlled stop. (STOPPING itself is not
   required on the stream: the state is conflated and a stop from low speed lasts a few ms.)
5. SIGTERM to the server and SIGINT to the plant: both exit 0; the plant counted one grasp per
   picked item and no empty grasp.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path


class CheckError(Exception):
    pass


def fail(msg: str) -> None:
    raise CheckError(msg)


def check(cond: bool, msg: str) -> None:
    if not cond:
        fail(msg)


def read_ready(path: Path) -> dict[str, str]:
    return dict(line.split("=", 1) for line in path.read_text().splitlines() if "=" in line)


def scrape(port: str, name: str) -> float:
    """Sum of the samples of one metric family (all label sets) from the server's /metrics."""
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/metrics", timeout=5) as resp:
        text = resp.read().decode()
    total, found = 0.0, False
    for line in text.splitlines():
        if line.startswith(name + " ") or line.startswith(name + "{"):
            total += float(line.rsplit(" ", 1)[1])
            found = True
    if not found:
        raise CheckError(f"no metric {name}")
    return total


def scrape_labelled(port: str, name: str, label: str) -> float:
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/metrics", timeout=5) as resp:
        text = resp.read().decode()
    for line in text.splitlines():
        if line.startswith(name + "{") and label in line:
            return float(line.rsplit(" ", 1)[1])
    raise CheckError(f"no metric {name} with {label}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", required=True)
    ap.add_argument("--plant", required=True)
    ap.add_argument("--repo", required=True, type=Path)
    ap.add_argument("--launcher", action="append", default=[],
                    help="prefix for the server and plant commands (repeatable)")
    ap.add_argument("--plan-timeout", type=float, default=240.0,
                    help="s from PickPlace to MOVING (debug builds plan slowly)")
    args = ap.parse_args()

    sys.path.insert(0, str(args.repo / "clients" / "python"))
    sys.path.insert(0, str(args.repo / "bench" / "jobs"))
    from rcs_client.client import RcsClient  # noqa: E402
    from rcs_client.protocol import RobotMode  # noqa: E402
    from job_client import Pinger  # noqa: E402

    work = Path(tempfile.mkdtemp(prefix="rcs_job_e2e_"))
    shm = f"/rcs_job_e2e_{os.getpid()}"
    ready, report = work / "ready", work / "jobs.jsonl"
    plant_stats = work / "plant_stats.json"
    plant_out, server_out = work / "plant.txt", work / "server.txt"
    plant_cmd = [*args.launcher, args.plant, "--shm", shm, "--seed", "0", "--boxes", "8",
                 "--priority", "0", "--no-mlock", "--server-tolerance", "100", "--unlink",
                 "--stats-out", str(plant_stats)]
    server_cmd = [*args.launcher, args.server, "--config", str(args.repo / "docker/rcs_server.conf"),
                  "--shm", shm, "--priority", "0", "--cpu", "-1", "--no-mlock",
                  "--overrun-limit", "0", "--api-router", "tcp://127.0.0.1:*",
                  "--api-pub", "tcp://127.0.0.1:*", "--metrics-host", "127.0.0.1",
                  "--metrics-port", "0", "--log-file", "", "--job-report", str(report),
                  "--ready-file", str(ready), "--quiet"]
    print("$ " + " ".join(plant_cmd))
    print("$ " + " ".join(server_cmd))
    plant = subprocess.Popen(plant_cmd, stdout=plant_out.open("wb"), stderr=subprocess.STDOUT)
    server = None
    client = None
    pinger = None
    try:
        deadline = time.monotonic() + 120
        while not Path("/dev/shm" + shm).exists():
            check(plant.poll() is None, f"plant exited early:\n{plant_out.read_text()}")
            check(time.monotonic() < deadline, "the plant created no process image")
            time.sleep(0.05)
        server = subprocess.Popen(server_cmd, stdout=server_out.open("wb"),
                                  stderr=subprocess.STDOUT)
        while not ready.exists() or "pub=" not in ready.read_text():
            check(server.poll() is None, f"server exited early:\n{server_out.read_text()}")
            check(time.monotonic() < deadline, "no ready file")
            time.sleep(0.05)
        info = read_ready(ready)
        order = [int(i) for i in info["pick_order"].split(",")]
        names = info["items"].split(",")
        print(f"ready: router {info['router']}, pub {info['pub']}, pick order {order}")

        client = RcsClient(info["router"], info["pub"], timeout=2.0, retries=2)
        pinger = Pinger(info["router"], 0.02)
        pinger.start()
        stream = client.subscribe_state(conflate=True, timeout=5.0)
        first = next(stream)
        check(first.mode == RobotMode.IDLE, f"initial mode {first.mode}")
        check(len(first.items) == 8, f"the state carries {len(first.items)} items, not 8")
        initial = [tuple(p[:3]) for p in first.items]

        def wait_moving(stream, job, t0):
            """Reads states until `job` is MOVING; fails at once if it ends before that."""
            seen = False
            while True:
                s = next(stream)
                if s.job_id == job:
                    seen = True
                    if s.mode == RobotMode.MOVING:
                        return time.monotonic()
                elif seen:
                    time.sleep(0.5)  # the report line follows the state by a moment
                    fail(f"job {job} ended in {s.mode.name} before MOVING\n"
                         f"report: {report.read_text() if report.exists() else ''}\n"
                         f"{server_out.read_text()[-3000:]}")
                check(time.monotonic() - t0 < args.plan_timeout,
                      f"job {job} not MOVING after {args.plan_timeout:.0f} s (mode "
                      f"{s.mode.name}, job_id {s.job_id})\n{server_out.read_text()[-3000:]}")

        # --- 2. one item, to the end ---------------------------------------------------------
        item = order[0]
        t0 = time.monotonic()
        job = client.pick_place(item)
        moving_at = None
        seen = False
        while True:
            s = next(stream)
            if s.job_id == job:
                seen = True
                if moving_at is None and s.mode == RobotMode.MOVING:
                    moving_at = time.monotonic()
                    print(f"job {job} ({names[item]}): MOVING after {moving_at - t0:.2f} s")
            check(s.mode not in (RobotMode.FAULT, RobotMode.ESTOP),
                  f"job {job}: {s.mode.name}, fault code {s.fault_code}\n"
                  f"{server_out.read_text()[-3000:]}")
            if seen and s.job_id == 0 and s.mode == RobotMode.IDLE:
                break
            limit = args.plan_timeout if moving_at is None else 120.0
            check(time.monotonic() - (moving_at or t0) < limit,
                  f"job {job}: still {s.mode.name} after {limit:.0f} s")
        check(moving_at is not None, f"job {job} never reached MOVING")
        # The planner writes the report line after the RT thread's verdict, a moment after IDLE.
        deadline = time.monotonic() + 10
        while not report.exists() or not report.read_text().strip():
            check(time.monotonic() < deadline, "no report line for the job")
            time.sleep(0.05)
        lines = [json.loads(x) for x in report.read_text().splitlines()]
        check(len(lines) == 1, f"{len(lines)} report lines")
        r = lines[0]
        check(r["outcome"] == "done", f"report: {r}")
        check(r["motions"] == 11, f"motions {r['motions']} (expected 10 + return)")
        rest = r["rest"][0]
        check(rest["item"] == names[item], f"rest: {r['rest']}")
        # The planner releases items 2 mm above the board (place_clearance): allow 1 cm in all.
        check(rest["error_m"] < 0.01, f"{names[item]} came to rest {rest['error_m']:.4f} m off")
        s = next(stream)
        moved = math.dist(initial[item], tuple(s.items[item][:3]))
        check(moved > 0.2, f"{names[item]} moved only {moved:.3f} m")
        check(s.held_item == -1, f"held item {s.held_item} after the job")
        print(f"job {job}: done, {r['motions']} motions, job {r['job_s']:.2f} s, "
              f"{names[item]} moved {moved:.3f} m, rest error {rest['error_m'] * 1e3:.1f} mm")

        # --- 3. EStop during a job, then Reset -------------------------------------------------
        item = order[1]
        job = client.pick_place(item)
        t0 = time.monotonic()
        moving_at = wait_moving(stream, job, t0)
        print(f"job {job} ({names[item]}): MOVING after {moving_at - t0:.2f} s")
        while time.monotonic() - moving_at < 0.3:
            next(stream)
        client.estop()
        t_estop = time.monotonic()
        estop_seen = still_at = None
        while still_at is None:
            s = next(stream)
            if s.mode == RobotMode.ESTOP and estop_seen is None:
                estop_seen = time.monotonic()
            if estop_seen is not None and max(abs(v) for v in s.qd) < 0.01:
                still_at = time.monotonic()
            check(time.monotonic() - t_estop < 2.0,
                  f"after EStop: mode {s.mode.name}, max |qd| {max(abs(v) for v in s.qd):.3f}")
        print(f"job {job}: EStop -> ESTOP after {estop_seen - t_estop:.3f} s, "
              f"still after {still_at - t_estop:.3f} s")
        client.reset()
        t_reset = time.monotonic()
        while True:
            s = next(stream)
            if s.mode == RobotMode.IDLE:
                break
            check(time.monotonic() - t_reset < 5.0, f"after Reset: {s.mode.name}")
        deadline = time.monotonic() + 10
        while len(report.read_text().splitlines()) < 2:
            check(time.monotonic() < deadline, "no report line for the EStopped job")
            time.sleep(0.05)
        r = json.loads(report.read_text().splitlines()[1])
        check(r["outcome"] == "aborted", f"EStopped job: {r['outcome']}")
        print(f"Reset -> IDLE after {time.monotonic() - t_reset:.3f} s; job {job} aborted")

        # --- 4. the client goes silent mid-motion: controlled stop -------------------------------
        item = order[2]
        job = client.pick_place(item)
        t0 = time.monotonic()
        moving_at = wait_moving(stream, job, t0)
        print(f"job {job} ({names[item]}): MOVING after {moving_at - t0:.2f} s")
        while time.monotonic() - moving_at < 0.3:
            next(stream)
        losses_before = scrape(info["metrics_port"], "rcs_heartbeat_losses_total")
        controlled_before = scrape_labelled(info["metrics_port"], "rcs_stops_total",
                                            'kind="controlled"')
        pinger.stop()
        t_silent = time.monotonic()
        stopping_at = None
        while True:
            s = next(stream)
            if s.mode == RobotMode.STOPPING and stopping_at is None:
                stopping_at = time.monotonic()
            check(s.mode not in (RobotMode.FAULT, RobotMode.ESTOP),
                  f"silent client: {s.mode.name}\n{server_out.read_text()[-3000:]}")
            if s.job_id == 0 and s.mode == RobotMode.IDLE:
                break
            check(time.monotonic() - t_silent < 5.0,
                  f"silent client: still {s.mode.name}, job {s.job_id}\n"
                  f"{server_out.read_text()[-3000:]}")
        idle_at = time.monotonic()
        while max(abs(v) for v in s.qd) >= 0.01:
            s = next(stream)
            check(time.monotonic() - idle_at < 2.0,
                  f"silent client: IDLE but max |qd| {max(abs(v) for v in s.qd):.3f}")
        losses = scrape(info["metrics_port"], "rcs_heartbeat_losses_total") - losses_before
        controlled = scrape_labelled(info["metrics_port"], "rcs_stops_total",
                                     'kind="controlled"') - controlled_before
        stop_s = scrape(info["metrics_port"], "rcs_last_stop_duration_seconds")
        check(losses == 1, f"silent client: {losses:.0f} heartbeat losses, expected 1")
        check(controlled == 1, f"silent client: {controlled:.0f} controlled stops, expected 1")
        seen = (f"STOPPING seen after {stopping_at - t_silent:.3f} s" if stopping_at is not None
                else "STOPPING not on the conflated stream")
        print(f"job {job}: pings stopped -> IDLE after {idle_at - t_silent:.3f} s "
              f"(heartbeat timeout 0.5 s; {seen}); 1 heartbeat loss, 1 controlled stop "
              f"of {stop_s * 1e3:.0f} ms")
        deadline = time.monotonic() + 10
        while len(report.read_text().splitlines()) < 3:
            check(time.monotonic() < deadline, "no report line for the silent client's job")
            time.sleep(0.05)
        r = json.loads(report.read_text().splitlines()[2])
        check(r["outcome"] == "aborted", f"silent client's job: {r['outcome']}")
        stream.close()
    finally:
        if pinger is not None:
            pinger.stop()
        if client is not None:
            client.close()
        for proc, sig in ((server, signal.SIGTERM), (plant, signal.SIGINT)):
            if proc is not None and proc.poll() is None:
                proc.send_signal(sig)
        codes = []
        for proc in (server, plant):
            if proc is None:
                continue
            try:
                codes.append(proc.wait(timeout=30))
            except subprocess.TimeoutExpired:
                proc.kill()
                codes.append(proc.wait())

    check(codes == [0, 0], f"exit codes server/plant {codes}:\n{server_out.read_text()[-2000:]}")
    final = [x for x in server_out.read_text().splitlines() if x.startswith("final cycles=")]
    check(bool(final), "no 'final cycles=' line")
    print(final[0])
    stats = json.loads(plant_stats.read_text())
    check(stats.get("grasps", 0) >= 1 and stats.get("empty_grasps", -1) == 0,
          f"plant grasps {stats.get('grasps')}, empty grasps {stats.get('empty_grasps')}")
    print(f"plant: grasps {stats['grasps']}, empty grasps {stats['empty_grasps']}")
    for p in work.iterdir():
        p.unlink()
    work.rmdir()
    print("PASS")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except CheckError as e:
        print(f"FAIL: {e}")
        sys.exit(1)
