#!/usr/bin/env python3
"""Integration test: start rcs_server, scrape /metrics, stop it with SIGTERM, check the log.

Run by ctest (tests/integration/CMakeLists.txt):
    server_smoke.py --server PATH --repo DIR [--launcher PART ...] [--replay]

1. Starts rcs_server --config docker/rcs_server_fake.conf (the plant-less configuration:
   FakeDriver, scripted demo client) with the metrics on 127.0.0.1, an ephemeral port, a
   temporary log and a ready file. The scripted demo client drives the state machine. The
   compose configuration with the plant and the job pipeline is tested by job_e2e.py.
2. Waits for the ready file (pid, metrics port, log path), then GETs /healthz and scrapes
   /metrics twice, one second apart. Each scrape must follow the Prometheus text format
   rules (the same rules as tests/obs/prometheus_check.hpp) and carry the key series; the
   second scrape must show the loop and the logger moving on.
3. Sends SIGTERM to the server (the pid from the ready file, not a launcher) and expects exit
   code 0 and the "final cycles=" line.
4. With --replay: scripts/replay_log.py --check --max-drops 0 on the log it wrote.
"""

from __future__ import annotations

import argparse
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

SAMPLE = re.compile(
    r'^([a-zA-Z_:][a-zA-Z0-9_:]*)(\{([^}]*)\})? (\S+)$')
LABEL = re.compile(r'([a-zA-Z_][a-zA-Z0-9_]*)="((?:[^"\\]|\\.)*)"')


class CheckError(Exception):
    pass


def fail(msg: str) -> None:
    raise CheckError(msg)


def parse_value(text: str) -> float:
    if text in ("+Inf", "-Inf", "NaN"):
        return float(text.replace("Inf", "inf").replace("NaN", "nan"))
    return float(text)


def check_prometheus(text: str) -> dict[tuple[str, tuple], float]:
    """Validates the text format; returns {(name, sorted label items): value}."""
    if not text.endswith("\n"):
        fail("exposition does not end with a newline")
    helps: dict[str, str] = {}
    types: dict[str, str] = {}
    samples: dict[tuple[str, tuple], float] = {}
    seen_families: list[str] = []
    for n, line in enumerate(text.splitlines(), 1):
        if not line:
            fail(f"line {n}: empty line")
        if line.startswith("# HELP "):
            name = line.split(" ", 3)[2]
            if name in helps:
                fail(f"line {n}: second HELP for {name}")
            helps[name] = line
            continue
        if line.startswith("# TYPE "):
            _, _, name, typ = line.split(" ", 3)
            if typ not in ("counter", "gauge", "histogram", "summary", "untyped"):
                fail(f"line {n}: bad type {typ}")
            if name in types:
                fail(f"line {n}: second TYPE for {name}")
            if name not in helps:
                fail(f"line {n}: TYPE for {name} before its HELP")
            types[name] = typ
            seen_families.append(name)
            continue
        if line.startswith("#"):
            continue
        m = SAMPLE.match(line)
        if not m:
            fail(f"line {n}: not a sample: {line!r}")
        name, labels_text, value = m.group(1), m.group(3) or "", m.group(4)
        family = name
        for suffix in ("_bucket", "_sum", "_count"):
            if name.endswith(suffix) and types.get(name[: -len(suffix)]) == "histogram":
                family = name[: -len(suffix)]
        if family not in types:
            fail(f"line {n}: sample {name} has no TYPE line before it")
        if seen_families[-1] != family:
            fail(f"line {n}: sample {name} is not grouped under its family {family}")
        if types[family] == "counter" and not name.endswith("_total"):
            fail(f"line {n}: counter {name} does not end in _total")
        labels = tuple(sorted(LABEL.findall(labels_text)))
        key = (name, labels)
        if key in samples:
            fail(f"line {n}: duplicate series {name}{{{labels_text}}}")
        try:
            samples[key] = parse_value(value)
        except ValueError:
            fail(f"line {n}: bad value {value!r}")

    # Histograms: cumulative buckets ending in +Inf, which equals _count; _sum present.
    for family, typ in types.items():
        if typ != "histogram":
            continue
        groups: dict[tuple, list[tuple[float, float]]] = {}
        for (name, labels), v in samples.items():
            if name == family + "_bucket":
                le = dict(labels).get("le")
                if le is None:
                    fail(f"{family}: bucket without le")
                rest = tuple(kv for kv in labels if kv[0] != "le")
                groups.setdefault(rest, []).append((parse_value(le), v))
        if not groups:
            fail(f"{family}: histogram with no buckets")
        for rest, buckets in groups.items():
            buckets.sort()
            if not math.isinf(buckets[-1][0]):
                fail(f"{family}{rest}: no +Inf bucket")
            counts = [c for _, c in buckets]
            if any(b < a for a, b in zip(counts, counts[1:])):
                fail(f"{family}{rest}: buckets are not cumulative")
            count = samples.get((family + "_count", rest))
            total = samples.get((family + "_sum", rest))
            if count is None or total is None:
                fail(f"{family}{rest}: missing _sum or _count")
            if count != counts[-1]:
                fail(f"{family}{rest}: +Inf bucket {counts[-1]} != _count {count}")
    return samples


def value(samples, name: str, **labels) -> float:
    key = (name, tuple(sorted(labels.items())))
    if key not in samples:
        fail(f"missing series {name}{labels or ''}")
    return samples[key]


def get(url: str) -> tuple[str, str]:
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.headers.get("Content-Type", ""), r.read().decode()


GOOD = """# HELP x_seconds Example.
# TYPE x_seconds histogram
x_seconds_bucket{le="0.001"} 1
x_seconds_bucket{le="+Inf"} 3
x_seconds_sum 0.5
x_seconds_count 3
# HELP y_total Example.
# TYPE y_total counter
y_total 7
"""


def self_test() -> None:
    """Negative controls: the checker must reject each broken exposition."""
    check_prometheus(GOOD)
    broken = {
        "no +Inf": GOOD.replace('le="+Inf"', 'le="1"'),
        "not cumulative": GOOD.replace('le="0.001"} 1', 'le="0.001"} 4'),
        "+Inf != count": GOOD.replace("x_seconds_count 3", "x_seconds_count 2"),
        "no _sum": GOOD.replace("x_seconds_sum 0.5\n", ""),
        "no TYPE": GOOD.replace("# TYPE y_total counter\n", ""),
        "TYPE before HELP": GOOD.replace("# HELP y_total Example.\n# TYPE y_total counter",
                                         "# TYPE y_total counter\n# HELP y_total Example."),
        "counter without _total": GOOD.replace("y_total", "y_count_things"),
        "duplicate series": GOOD + "y_total 8\n",
        "bad value": GOOD.replace("y_total 7", "y_total seven"),
        "no final newline": GOOD[:-1],
    }
    for what, text in broken.items():
        try:
            check_prometheus(text)
        except CheckError:
            continue
        raise SystemExit(f"FAIL: the format checker accepted a broken exposition ({what})")
    print(f"format checker: accepts the good sample, rejects {len(broken)} broken ones")


def main() -> int:
    try:
        return run()
    except CheckError as e:
        print(f"FAIL: {e}", file=sys.stderr)
        return 1


def run() -> int:
    self_test()
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", required=True)
    ap.add_argument("--repo", required=True, type=Path)
    ap.add_argument("--launcher", action="append", default=[],
                    help="command prefix (repeat), e.g. the tsan launcher")
    ap.add_argument("--replay", action="store_true", help="check the log with replay_log.py")
    ap.add_argument("--ready-timeout", type=float, default=30.0)
    args = ap.parse_args()

    work = Path(tempfile.mkdtemp(prefix="rcs_server_smoke_"))
    ready = work / "ready"
    log_file = work / "server.rcslog"
    out_path = work / "stdout.txt"
    cmd = [*args.launcher, args.server, "--config", str(args.repo / "docker/rcs_server_fake.conf"),
           "--metrics-host", "127.0.0.1", "--metrics-port", "0", "--cpu", "-1",
           "--log-file", str(log_file), "--ready-file", str(ready), "--quiet"]
    print("$ " + " ".join(cmd))
    with open(out_path, "wb") as out:
        proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + args.ready_timeout
        while not ready.exists():
            if proc.poll() is not None:
                fail(f"server exited early with {proc.returncode}:\n{out_path.read_text()}")
            if time.monotonic() > deadline:
                fail("no ready file")
            time.sleep(0.05)
        info = dict(line.split("=", 1) for line in ready.read_text().split())
        pid, port = int(info["pid"]), int(info["metrics_port"])
        print(f"ready: pid {pid}, metrics port {port}")
        base = f"http://127.0.0.1:{port}"

        _, health = get(base + "/healthz")
        if health != "ok\n":
            fail(f"/healthz returned {health!r}")

        time.sleep(1.0)  # let the demo client start moving
        ctype, first = get(base + "/metrics")
        if not ctype.startswith("text/plain") or "version=0.0.4" not in ctype:
            fail(f"bad Content-Type {ctype!r}")
        s1 = check_prometheus(first)
        time.sleep(1.0)
        _, second = get(base + "/metrics")
        s2 = check_prometheus(second)

        for s in (s1, s2):
            one_hot = [v for (n, _), v in s.items() if n == "rcs_state"]
            if len(one_hot) != 7 or sum(one_hot) != 1.0:
                fail(f"rcs_state is not one-hot over 7 states: {one_hot}")
            value(s, "rcs_loop_wakeup_latency_seconds_count")
            value(s, "rcs_loop_duration_seconds_count")
            value(s, "rcs_loop_overruns_total")
            value(s, "rcs_heartbeat_age_seconds")
            value(s, "rcs_queue_depth", queue="log")
            value(s, "rcs_queue_depth", queue="requests")
            value(s, "rcs_faults_total", reason="overrun_storm")
            build = [(dict(labels), v) for (n, labels), v in s.items() if n == "rcs_build_info"]
            if len(build) != 1 or build[0][1] != 1.0 or build[0][0].get("driver") != "fake":
                fail(f"rcs_build_info is not one series with driver=fake and value 1: {build}")
        c1, c2 = value(s1, "rcs_loop_cycles_total"), value(s2, "rcs_loop_cycles_total")
        w1 = value(s1, "rcs_log_records_written_total")
        w2 = value(s2, "rcs_log_records_written_total")
        print(f"cycles {c1:.0f} -> {c2:.0f}, log records written {w1:.0f} -> {w2:.0f}, "
              f"{len(s2)} series, {len(second)} bytes")
        if not c2 > c1 + 200:
            fail("the RT loop did not advance by 200 cycles in one second")
        if not w2 > w1:
            fail("the logger did not write")
        if value(s2, "rcs_state_transitions_total") < 1:
            fail("the demo client caused no state transition")

        os.kill(pid, signal.SIGTERM)
        try:
            code = proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
            fail("server did not stop within 30 s of SIGTERM")
        output = out_path.read_text(errors="replace")
        if code != 0:
            fail(f"exit code {code}:\n{output}")
        final = [line for line in output.splitlines() if line.startswith("final cycles=")]
        if not final:
            fail(f"no 'final cycles=' line:\n{output}")
        print(final[0])
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()

    if args.replay:
        r = subprocess.run([sys.executable, str(args.repo / "scripts/replay_log.py"),
                            str(log_file), "--check", "--max-drops", "0", "--quiet"],
                           capture_output=True, text=True)
        print(r.stdout + r.stderr, end="")
        if r.returncode != 0:
            fail("replay_log.py --check failed")
    for p in (ready, log_file, out_path):
        p.unlink(missing_ok=True)
    work.rmdir()
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
