#!/usr/bin/env python3
"""Kitchen helper K2, end to end over the API: fetch every item of amc's standard kitchen.

Runs on the host (it drives Docker). The demo stack must be up with the kitchen settings:
  docker compose -f docker/compose.yml --env-file docker/kitchen.env --profile demo up -d

Trials: for each round, for each item, the plant and the server are restarted (a fresh kitchen,
every item in its shelf spot), then bench/jobs/job_client.py sends PickPlace(item) from inside
the server container, pings as the job's heartbeat and follows the state stream to the end. The
server's job report line for that job (kitchen_jobs.jsonl) gives the outcome, the timing and
where the item came to rest against the planned handover pose.

A trial counts as fetched when the job outcome is "done", the client saw the arm back in IDLE,
the item is off the suction cup, and it rests within 1 cm of its planned handover pose.

Then one sequence in a fresh kitchen: rice, tea, cereal, oats as four jobs. The counter has
three handover spots, so the fourth must fail cleanly ("no handover spot") without moving.

Writes docs/results/kitchen_helper/fetch_e2e.jsonl (one line per trial: the client's JSON and
the report line) and fetch_e2e_summary.txt.
  python bench/kitchen/run_fetch_e2e.py [--rounds 2]
"""
import argparse
import datetime
import json
import os
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(REPO, "docs", "results", "kitchen_helper")
COMPOSE = ["docker", "compose", "-f", "docker/compose.yml", "--env-file", "docker/kitchen.env",
           "--profile", "demo"]
REPORT = "/ws/build/robot-control-server/logs/kitchen_jobs.jsonl"
ITEMS = ["rice", "pasta", "sugar", "crackers", "cereal", "oats", "coffee", "tea"]
ENV = dict(os.environ, MSYS_NO_PATHCONV="1")


def sh(cmd, **kw):
    return subprocess.run(cmd, cwd=REPO, env=ENV, capture_output=True, text=True, **kw)


def fresh_kitchen():
    sh(COMPOSE + ["stop", "server", "plant"])
    for _ in range(5):
        if sh(COMPOSE + ["up", "-d"]).returncode == 0:
            break
        time.sleep(3)
    end = time.time() + 180
    while time.time() < end:
        st = sh(["docker", "inspect", "-f", "{{.State.Health.Status}}", "rcs-server-1"]).stdout.strip()
        if st == "healthy":
            time.sleep(2)
            return
        time.sleep(1)
    raise RuntimeError("server not healthy after restart")


def report_lines():
    r = sh(["docker", "exec", "rcs-server-1", "cat", REPORT])
    return [json.loads(l) for l in r.stdout.splitlines() if l.strip()]


def run_job(index):
    before = len(report_lines())
    r = sh(["docker", "exec", "-w", "/ws/robot-control-server", "rcs-server-1", "python3",
            "bench/jobs/job_client.py", "--items", str(index), "--timeout", "90"])
    try:
        client = json.loads(r.stdout.strip().splitlines()[-1])
    except (ValueError, IndexError):
        client = {"outcome": "client_error", "stderr": r.stderr[-500:]}
    client.pop("item_poses", None)
    report = None
    for _ in range(50):  # the report line is written when the job ends
        lines = report_lines()
        if len(lines) > before:
            report = lines[-1]
            break
        time.sleep(0.1)
    return client, report


def fetched(client, report):
    if report is None or report.get("outcome") != "done" or client.get("outcome") != "done":
        return False
    if client.get("held_item", -1) != -1 or not report.get("rest"):
        return False
    return all(r["error_m"] <= 0.01 for r in report["rest"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rounds", type=int, default=2)
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    rows = []
    commit = sh(["git", "rev-parse", "--short", "HEAD"]).stdout.strip()
    amc = sh(["git", "-C", "../arm-motion-control", "rev-parse", "--short", "HEAD"]).stdout.strip()
    started = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    for rnd in range(args.rounds):
        for i, name in enumerate(ITEMS):
            fresh_kitchen()
            client, report = run_job(i)
            ok = fetched(client, report)
            row = {"trial": "single", "round": rnd, "item": name, "fetched": ok,
                   "client": client, "report": report}
            rows.append(row)
            print(f"round {rnd} {name:<9} fetched={ok} job_s={report and report.get('job_s')} "
                  f"first_motion_s={report and report.get('command_to_first_motion_s')} "
                  f"failure={report and report.get('failure')!r}", flush=True)
    fresh_kitchen()
    for name in ["rice", "tea", "cereal", "oats"]:
        client, report = run_job(ITEMS.index(name))
        ok = fetched(client, report)
        rows.append({"trial": "sequence", "item": name, "fetched": ok, "client": client,
                     "report": report})
        print(f"sequence {name:<9} fetched={ok} outcome={report and report.get('outcome')} "
              f"modes={client.get('modes')} failure={report and report.get('failure')!r}",
              flush=True)

    with open(os.path.join(OUT, "fetch_e2e.jsonl"), "w") as f:
        f.write(json.dumps({"started": started, "rcs_commit": commit, "amc_commit": amc,
                            "stack": "docker compose --env-file docker/kitchen.env --profile demo"})
                + "\n")
        for r in rows:
            f.write(json.dumps(r) + "\n")

    singles = [r for r in rows if r["trial"] == "single"]
    lines = [f"# {started}, rcs {commit}, amc {amc}; Docker Desktop (WSL2), not a real-time kernel",
             f"single fetches, fresh kitchen each: {sum(r['fetched'] for r in singles)} of "
             f"{len(singles)} fetched",
             "item       fetched  job time (s)      command to first motion (s)  rest error (mm)"]
    for name in ITEMS:
        rs = [r for r in singles if r["item"] == name]
        jt = [r["report"]["job_s"] for r in rs if r["report"] and r["report"].get("job_s")]
        fm = [r["report"]["command_to_first_motion_s"] for r in rs
              if r["report"] and r["report"].get("command_to_first_motion_s")]
        er = [x["error_m"] * 1000 for r in rs if r["report"] and r["report"].get("rest")
              for x in r["report"]["rest"]]
        fmt = lambda v: f"{min(v):.2f}-{max(v):.2f}" if v else "-"
        lines.append(f"{name:<10} {sum(r['fetched'] for r in rs)}/{len(rs)}      {fmt(jt):<17} "
                     f"{fmt(fm):<28} {fmt(er)}")
    all_jt = [r["report"]["job_s"] for r in singles if r["report"] and r["report"].get("job_s")]
    if all_jt:
        lines.append(f"job time over all single fetches: median {statistics.median(all_jt):.2f} s, "
                     f"max {max(all_jt):.2f} s")
    seq = [r for r in rows if r["trial"] == "sequence"]
    lines.append("sequence in one kitchen (three handover spots): " + ", ".join(
        f"{r['item']} {'fetched' if r['fetched'] else 'NOT fetched'}"
        + ("" if r["fetched"] else f" ({(r['report'] or {}).get('failure', '')[:60]})")
        for r in seq))
    text = "\n".join(lines) + "\n"
    with open(os.path.join(OUT, "fetch_e2e_summary.txt"), "w") as f:
        f.write(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
