#!/usr/bin/env python3
"""Replay an rcs binary log (.rcslog): check it, summarise it, plot it.

    scripts/replay_log.py LOG --check                  # validate; exit 1 on any problem
    scripts/replay_log.py LOG --summary out.md         # text summary (also printed)
    scripts/replay_log.py LOG --json out.json          # the same numbers, machine-readable
    scripts/replay_log.py LOG --plot out.png [--joints 0,1,2] [--start S] [--end S]

The file describes itself (include/rcs/obs/log_record.hpp): a 64-byte header (magic
"RCSLOG", version, header size, record size, ...), then schema text ("fields=name:type:
count:offset,..." and the enum names), then fixed-size records. The numpy dtype is built
from that schema, so this script never hard-codes the record layout; it fails if the
schema does not tile the record size exactly.

What the summary counts:
  logger drops      gaps in the cycle counter (the RT thread numbers every cycle it runs;
                    a record the logger ring could not take leaves a hole)
  missed periods    scheduled wake-ups more than one period apart (the RT loop skipped
                    periods after an overrun)
  overruns          records whose prev_overrun flag is set
Needs numpy; --plot also needs matplotlib.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

MAGIC = b"RCSLOG\x00\x00"
SUPPORTED_VERSION = 1
HEADER = struct.Struct("<8sIIIIqqqII8s")  # LogFileHeader, 64 bytes
assert HEADER.size == 64


class LogError(Exception):
    """The file is not a valid rcs log."""


@dataclass
class RcsLog:
    path: Path
    version: int
    header_size: int
    record_size: int
    num_joints: int
    period_ns: int
    start_monotonic_ns: int
    start_realtime_ns: int
    meta: dict[str, str]
    records: np.ndarray
    trailing_bytes: int
    names: dict[str, list[str]] = field(default_factory=dict)

    def enum(self, key: str, code: int) -> str:
        values = self.names.get(key, [])
        return values[code] if 0 <= code < len(values) else f"{key}#{code}"

    def flag_mask(self, name: str) -> int:
        flags = self.names.get("flags", [])
        if name not in flags:
            raise LogError(f"flag '{name}' is not in the schema")
        return 1 << flags.index(name)


def load(path: str | Path) -> RcsLog:
    path = Path(path)
    data = path.read_bytes()
    if len(data) < HEADER.size:
        raise LogError(f"{path}: {len(data)} bytes, shorter than the 64-byte header")
    (magic, version, header_size, record_size, num_joints, period_ns, start_mono,
     start_real, schema_size, _r0, _r1) = HEADER.unpack_from(data)
    if magic != MAGIC:
        raise LogError(f"{path}: bad magic {magic!r}")
    if version != SUPPORTED_VERSION:
        raise LogError(f"{path}: version {version}, this script reads {SUPPORTED_VERSION}")
    if header_size < HEADER.size + schema_size or header_size > len(data):
        raise LogError(f"{path}: header_size {header_size} inconsistent (schema {schema_size})")
    schema = data[HEADER.size:HEADER.size + schema_size].decode("ascii")
    meta: dict[str, str] = {}
    for line in schema.splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            meta[key.strip()] = value.strip()
    if "fields" not in meta:
        raise LogError(f"{path}: schema has no fields= line")

    names, formats, offsets = [], [], []
    expected = 0
    for spec in meta["fields"].split(","):
        name, typ, count, offset = spec.split(":")
        count, offset = int(count), int(offset)
        if offset != expected:
            raise LogError(f"{path}: field {name} at offset {offset}, expected {expected}")
        dt = np.dtype("<" + typ)
        names.append(name)
        formats.append(dt if count == 1 else (dt, (count,)))
        offsets.append(offset)
        expected = offset + dt.itemsize * count
    if expected != record_size:
        raise LogError(f"{path}: fields cover {expected} bytes, record_size is {record_size}")
    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets,
                      "itemsize": record_size})

    body = len(data) - header_size
    count = body // record_size
    records = np.frombuffer(data, dtype=dtype, count=count, offset=header_size)
    log = RcsLog(path, version, header_size, record_size, num_joints, period_ns, start_mono,
                 start_real, meta, records, body - count * record_size)
    for key in ("states", "events", "faults", "modes", "flags"):
        if key in meta:
            log.names[key] = meta[key].split(",")
    return log


def check(log: RcsLog) -> list[str]:
    """Structural problems. An empty list means the log is sound."""
    r = log.records
    problems = []
    if log.trailing_bytes:
        problems.append(f"{log.trailing_bytes} trailing bytes (a partial record)")
    if len(r) == 0:
        problems.append("no records")
        return problems
    if np.any(np.diff(r["cycle"].astype(np.int64)) <= 0):
        problems.append("cycle numbers are not strictly increasing")
    if np.any(np.diff(r["scheduled_ns"]) <= 0):
        problems.append("scheduled times are not strictly increasing")
    if np.any(r["wake_ns"] < r["scheduled_ns"] - 1_000_000):
        problems.append("a wake-up is more than 1 ms before its scheduled time")
    if np.any(r["end_ns"] < r["wake_ns"]):
        problems.append("a cycle ends before it wakes")
    for name in ("q", "qd", "tau", "q_ref", "qd_ref", "cmd"):
        if not np.all(np.isfinite(r[name])):
            problems.append(f"non-finite values in {name}")
    if len(log.names.get("states", [])) and r["state"].max() >= len(log.names["states"]):
        problems.append("state code out of range")
    return problems


def _pct(values: np.ndarray, q: float) -> float:
    return float(np.percentile(values, q)) if len(values) else float("nan")


def summarize(log: RcsLog) -> dict:
    r = log.records
    period = log.period_ns or 1
    cycles = r["cycle"].astype(np.int64)
    sched = r["scheduled_ns"]
    wake_us = (r["wake_ns"] - sched) / 1e3
    dur_us = (r["end_ns"] - r["wake_ns"]) / 1e3
    flags = r["flags"]

    out: dict = {
        "file": log.path.name,
        "records": int(len(r)),
        "record_size": log.record_size,
        "period_ns": int(log.period_ns),
        "first_cycle": int(cycles[0]),
        "last_cycle": int(cycles[-1]),
        "span_s": float((sched[-1] - sched[0]) / 1e9),
        "logger_drops": int(np.sum(np.diff(cycles) - 1)),
        "missed_periods": int(np.sum(np.maximum(np.round(np.diff(sched) / period) - 1, 0))),
        "overruns": int(np.count_nonzero(flags & log.flag_mask("prev_overrun"))),
        "heartbeat_expired_cycles": int(np.count_nonzero(flags & log.flag_mask("heartbeat_expired"))),
        "read_errors": int(np.count_nonzero(flags & log.flag_mask("read_error"))),
        "write_errors": int(np.count_nonzero(flags & log.flag_mask("write_error"))),
        "wake_latency_us": {"p50": _pct(wake_us, 50), "p99": _pct(wake_us, 99),
                            "p99.9": _pct(wake_us, 99.9), "max": float(wake_us.max())},
        "cycle_duration_us": {"p50": _pct(dur_us, 50), "p99": _pct(dur_us, 99),
                              "p99.9": _pct(dur_us, 99.9), "max": float(dur_us.max())},
        "meta": {k: v for k, v in log.meta.items()
                 if k not in ("fields", "states", "events", "faults", "modes", "flags")},
    }

    states = r["state"]
    dt_s = np.diff(sched, append=sched[-1] + period) / 1e9
    out["time_in_state_s"] = {log.enum("states", s): float(dt_s[states == s].sum())
                              for s in np.unique(states)}

    err = np.abs(r["q_ref"] - r["q"]).max(axis=1)
    state_names = log.names.get("states", [])
    moving = (states == state_names.index("Moving")) if "Moving" in state_names \
        else np.zeros(len(r), bool)
    out["tracking_error_rad"] = {
        "max_moving": float(err[moving].max()) if moving.any() else float("nan"),
        "p99_moving": _pct(err[moving], 99) if moving.any() else float("nan"),
    }

    t0 = sched[0]
    transitions = []
    idx = np.flatnonzero(flags & log.flag_mask("transition"))
    for i in idx:
        prev = int(states[i - 1]) if i > 0 else None
        transitions.append({
            "t_s": round(float((sched[i] - t0) / 1e9), 4),
            "cycle": int(cycles[i]),
            "from": log.enum("states", prev) if prev is not None else "?",
            "to": log.enum("states", int(states[i])),
            "event": log.enum("events", int(r["event"][i])) if r["event"][i] != 0xFF else "-",
        })
    out["transitions"] = transitions

    stops = []
    for i in np.flatnonzero(flags & log.flag_mask("stop_done")):
        stops.append({"t_s": round(float((sched[i] - t0) / 1e9), 4), "cycle": int(cycles[i]),
                      "state": log.enum("states", int(states[i]))})
    out["stops_done"] = stops
    return out


def format_summary(s: dict) -> str:
    w, d = s["wake_latency_us"], s["cycle_duration_us"]
    lines = [
        f"# Replay of {s['file']}",
        "",
        f"- records: {s['records']} x {s['record_size']} B, cycles {s['first_cycle']}"
        f"..{s['last_cycle']}, span {s['span_s']:.3f} s, period {s['period_ns'] / 1e6:g} ms",
        f"- logger drops (cycle gaps): {s['logger_drops']}",
        f"- missed periods (skipped after overruns): {s['missed_periods']}",
        f"- overrun cycles: {s['overruns']}; heartbeat-expired cycles: "
        f"{s['heartbeat_expired_cycles']}; driver read/write errors: {s['read_errors']}"
        f"/{s['write_errors']}",
        f"- wake-up latency us: p50 {w['p50']:.1f}, p99 {w['p99']:.1f}, p99.9 {w['p99.9']:.1f},"
        f" max {w['max']:.1f}",
        f"- cycle duration us: p50 {d['p50']:.1f}, p99 {d['p99']:.1f}, p99.9 {d['p99.9']:.1f},"
        f" max {d['max']:.1f}",
        f"- tracking error while Moving, rad: max {s['tracking_error_rad']['max_moving']:.5f},"
        f" p99 {s['tracking_error_rad']['p99_moving']:.5f}",
    ]
    if s["meta"]:
        lines.append("- run settings: " + ", ".join(f"{k}={v}" for k, v in s["meta"].items()))
    lines += ["", "| state | time (s) |", "|---|---:|"]
    lines += [f"| {k} | {v:.3f} |" for k, v in s["time_in_state_s"].items()]
    lines += ["", "Transitions, from the per-cycle records: several transitions in one cycle (Idle ->",
              "Planning -> Moving when a jog is accepted) show as one row, with the last event.", "",
              "| t (s) | cycle | from | to | event |", "|---:|---:|---|---|---|"]
    lines += [f"| {t['t_s']:.3f} | {t['cycle']} | {t['from']} | {t['to']} | {t['event']} |"
              for t in s["transitions"]]
    return "\n".join(lines) + "\n"


# --- plot -----------------------------------------------------------------------------------
# Light chart surface, recessive hairline grid, three categorical slots for joints (validated
# all-pairs for colour-vision deficiency), grey dashed reference traces, one axis per panel.
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
SERIES = ["#257de0", "#f47230", "#00b894"]
CRITICAL = "#dc3c3d"


def plot(log: RcsLog, out: Path, joints: list[int], start: float | None, end: float | None,
         title: str | None) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    r = log.records
    t = (r["scheduled_ns"] - r["scheduled_ns"][0]) / 1e9
    keep = np.ones(len(r), bool)
    if start is not None:
        keep &= t >= start
    if end is not None:
        keep &= t <= end
    r, t = r[keep], t[keep]
    if len(r) == 0:
        raise LogError("no records in the requested time window")

    plt.rcParams.update({
        "font.family": "sans-serif", "font.size": 9, "axes.edgecolor": AXIS,
        "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
        "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
        "grid.color": GRID, "grid.linewidth": 0.6, "grid.linestyle": "-",
        "lines.solid_capstyle": "round", "lines.solid_joinstyle": "round",
        "legend.frameon": False, "legend.fontsize": 8,
    })
    heights = [2.2, 1.3, 1.6, 1.6, 1.3, 1.6, 1.6]
    fig, axes = plt.subplots(len(heights), 1, sharex=True, figsize=(11, 15),
                             gridspec_kw={"height_ratios": heights, "hspace": 0.32})
    ax_q, ax_err, ax_v, ax_tau, ax_hb, ax_t, ax_s = axes

    def label(ax, text, unit):
        ax.set_title(text, loc="left", fontsize=9.5, color=INK, pad=4)
        ax.set_ylabel(unit)

    def top_legend(ax, ncol):  # on the title line, right-aligned: never over the data
        ax.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=ncol, borderaxespad=0.1,
                  handlelength=2.2, columnspacing=1.2)

    # 1. Position: measured (colour) and reference (grey dashed, drawn on top).
    for k, j in enumerate(joints):
        ax_q.plot(t, r["q"][:, j], color=SERIES[k % 3], lw=1.6, label=f"J{j + 1} measured")
        ax_q.plot(t, r["q_ref"][:, j], color=INK2, lw=0.9, ls=(0, (6, 4)))
        ax_q.annotate(f"J{j + 1}", (t[-1], r["q"][-1, j]), xytext=(4, 0),
                      textcoords="offset points", va="center", fontsize=8, color=INK)
    ax_q.plot([], [], color=INK2, lw=0.9, ls=(0, (6, 4)), label="reference")
    top_legend(ax_q, len(joints) + 1)
    label(ax_q, "Joint position: measured vs reference", "rad")

    # 2. Tracking error, worst joint.
    err = np.abs(r["q_ref"] - r["q"]).max(axis=1) * 1e3
    ax_err.plot(t, err, color=SERIES[0], lw=1.2)
    label(ax_err, "Tracking error |q_ref - q|, worst of 6 joints", "mrad")

    # 3. Velocity command vs measured, first joint shown.
    j0 = joints[0]
    ax_v.plot(t, r["qd"][:, j0], color=SERIES[0], lw=1.6, label=f"J{j0 + 1} measured")
    ax_v.plot(t, r["cmd"][:, j0], color=INK2, lw=0.9, ls=(0, (6, 4)),
              label=f"J{j0 + 1} velocity command")
    top_legend(ax_v, 2)
    label(ax_v, f"Joint {j0 + 1} velocity: command sent vs measured", "rad/s")

    # 4. Torque.
    for k, j in enumerate(joints):
        ax_tau.plot(t, r["tau"][:, j], color=SERIES[k % 3], lw=1.1, label=f"J{j + 1}")
    top_legend(ax_tau, len(joints))
    label(ax_tau, "Joint torque (measured)", "N·m")

    # 5. Heartbeat age with the watchdog timeout.
    age = r["heartbeat_age_ns"].astype(float)
    age[age < 0] = np.nan
    age_ms = age / 1e6
    timeout_ms = float(log.meta.get("heartbeat_timeout_ns", "nan")) / 1e6
    top = 2.5 * timeout_ms if np.isfinite(timeout_ms) else np.nanmax(age_ms)
    ax_hb.plot(t, np.minimum(age_ms, top), color=SERIES[0], lw=1.2)
    if np.isfinite(timeout_ms):
        ax_hb.axhline(timeout_ms, color=INK2, lw=1.0, ls=(0, (6, 4)))
        ax_hb.annotate(f"timeout {timeout_ms:g} ms", (t[-1], timeout_ms), xytext=(-2, 3),
                       textcoords="offset points", ha="right", fontsize=8, color=INK2)
    ax_hb.set_ylim(0, top * 1.05)
    label(ax_hb, f"Heartbeat age (clipped at {top:g} ms)", "ms")

    # 6. Timing: wake-up latency and cycle duration, log scale, with the period.
    wake_us = np.maximum((r["wake_ns"] - r["scheduled_ns"]) / 1e3, 0.1)
    dur_us = np.maximum((r["end_ns"] - r["wake_ns"]) / 1e3, 0.1)
    ax_t.plot(t, wake_us, color=SERIES[0], lw=0.7, label="wake-up latency")
    ax_t.plot(t, dur_us, color=SERIES[1], lw=0.7, label="cycle duration")
    over = (r["flags"] & log.flag_mask("prev_overrun")) != 0
    if over.any():
        ax_t.plot(t[over], np.full(over.sum(), 3.0 * log.period_ns / 1e3), "|", color=CRITICAL,
                  ms=8,
                  label=f"overrun ({int(over.sum())})")
    period_us = log.period_ns / 1e3
    ax_t.axhline(period_us, color=INK2, lw=1.0, ls=(0, (6, 4)))
    ax_t.annotate(f"period {period_us:g} µs", (t[-1], period_us), xytext=(-2, 3),
                  textcoords="offset points", ha="right", fontsize=8, color=INK2)
    ax_t.set_yscale("log")
    top_legend(ax_t, 3)
    label(ax_t, "Loop timing (non-RT kernel unless stated)", "µs")

    # 7. Safety state as a step trace on a categorical axis.
    states = log.names.get("states", [])
    ax_s.step(t, r["state"], where="post", color=SERIES[0], lw=1.6)
    ax_s.set_yticks(range(len(states)), states)
    ax_s.set_ylim(-0.5, len(states) - 0.5)
    ax_s.invert_yaxis()
    label(ax_s, "Safety state", "")
    ax_s.set_xlabel("time since log start (s)")
    ax_s.set_xlim(t[0], t[-1])

    s = summarize(log)
    head = title or f"rcs replay: {log.path.name}"
    sub = (f"{len(r)} of {s['records']} cycles shown. Whole log: logger drops "
           f"{s['logger_drops']}, missed periods {s['missed_periods']}, overruns {s['overruns']}; "
           f"wake-up p99 {s['wake_latency_us']['p99']:.0f} µs, max "
           f"{s['wake_latency_us']['max']:.0f} µs")
    fig.subplots_adjust(top=0.945)
    fig.suptitle(head, x=0.07, y=0.985, ha="left", fontsize=12, color=INK)
    fig.text(0.07, 0.968, sub, ha="left", fontsize=9, color=INK2)
    fig.savefig(out, dpi=130, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--check", action="store_true", help="exit 1 if the log is not sound")
    ap.add_argument("--max-drops", type=int, default=None,
                    help="with --check: also fail if more than N records were dropped")
    ap.add_argument("--summary", type=Path, help="write the Markdown summary here")
    ap.add_argument("--json", type=Path, help="write the summary as JSON here")
    ap.add_argument("--plot", type=Path, help="write a PNG here")
    ap.add_argument("--joints", default="0,1,2", help="joints to plot (0-based, up to 3)")
    ap.add_argument("--start", type=float, help="plot from this time (s)")
    ap.add_argument("--end", type=float, help="plot up to this time (s)")
    ap.add_argument("--title", help="plot title")
    ap.add_argument("--quiet", action="store_true", help="do not print the summary")
    args = ap.parse_args()

    try:
        log = load(args.log)
    except (LogError, OSError, ValueError) as e:
        print(f"replay_log: {e}", file=sys.stderr)
        return 1
    problems = check(log)
    if problems and not args.check:
        print("replay_log: warning: " + "; ".join(problems), file=sys.stderr)
    if args.check and problems:
        print("replay_log: CHECK FAILED: " + "; ".join(problems), file=sys.stderr)
        return 1
    if not len(log.records):
        return 1
    s = summarize(log)
    if args.check and args.max_drops is not None and s["logger_drops"] > args.max_drops:
        print(f"replay_log: CHECK FAILED: {s['logger_drops']} drops > {args.max_drops}",
              file=sys.stderr)
        return 1
    text = format_summary(s)
    if not args.quiet:
        print(text, end="")
    if args.summary:
        args.summary.write_text(text)
    if args.json:
        args.json.write_text(json.dumps(s, indent=2) + "\n")
    if args.plot:
        joints = [int(j) for j in args.joints.split(",")][:3]
        if any(j < 0 or j >= log.num_joints for j in joints):
            print("replay_log: --joints out of range", file=sys.stderr)
            return 1
        plot(log, args.plot, joints, args.start, args.end, args.title)
        print(f"plot: {args.plot}")
    if args.check:
        print(f"CHECK OK: {s['records']} records, {s['logger_drops']} dropped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
