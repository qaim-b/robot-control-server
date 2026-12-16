#!/usr/bin/env python3
"""Summarise bench/jitter results: summary.md (table) and jitter_ccdf.png (tail plot).

Usage: python3 bench/jitter/summarize_jitter.py docs/results/jitter
Reads <dir>/{idle,cpu,flood}.json written by rcs_bench_jitter.
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

SCENARIOS = [
    ("idle", "Idle"),
    ("cpu", "CPU stress (stress-ng)"),
    ("flood", "API flood (TCP loopback)"),
]
# Categorical slots 1-3 (blue, orange, aqua); orange/aqua are < 3:1 on white, so every line is
# also direct-labelled and drawn with its own dash pattern, and summary.md is the table view.
COLORS = ["#257de0", "#f47230", "#00b894"]
DASHES = ["-", "--", "-."]
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"

# PREEMPT_RT targets from PLAN.md M1. They only apply on a PREEMPT_RT kernel.
TARGET_MAX_US = 100.0
TARGET_P999_US = 50.0


def us(ns):
    return ns / 1000.0


def load(directory):
    runs = []
    for key, label in SCENARIOS:
        path = directory / f"{key}.json"
        if path.exists():
            runs.append((key, label, json.loads(path.read_text())))
    if not runs:
        sys.exit(f"no jitter results in {directory}")
    return runs


def verdict(value_us, target_us, rt_kernel):
    if not rt_kernel:
        return "N/A (not PREEMPT_RT)"
    return "PASS" if value_us < target_us else "FAIL"


def write_summary(directory, runs):
    env = runs[0][2]["environment"]
    rt_kernel = env["preempt_rt_kernel"]
    lines = [
        "# M1 jitter results: wake-up latency of the 1 kHz RT loop",
        "",
        f"- kernel (`uname -a`): `{env['uname_a']}`",
        f"- PREEMPT_RT kernel: **{'yes' if rt_kernel else 'NO'}**"
        + ("" if rt_kernel else " — these are **non-real-time** numbers (Docker Desktop / WSL2)"),
        f"- CPU: {env['cpu_model']}, {env['nproc']} logical CPUs",
        f"- build: {runs[0][2]['build']['compiler']}, {runs[0][2]['build']['build_type']}",
        f"- period {runs[0][2]['config']['period_ns'] / 1e6:g} ms, "
        f"{runs[0][2]['config']['duration_s']:g} s per scenario after "
        f"{runs[0][2]['config']['warmup_cycles']} warm-up cycles",
        "",
        "Wake-up latency = actual wake-up time − scheduled wake-up time "
        "(`clock_nanosleep(TIMER_ABSTIME)`). Percentiles are histogram upper bounds "
        "(≤ 3.1 % over-estimate); min and max are exact.",
        "",
        "| scenario | SCHED_FIFO | pinned | mlock | samples | p50 µs | p99 µs | p99.9 µs | "
        "max µs | loop max µs | overruns | page faults after warm-up (minor/major) |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for _key, label, run in runs:
        r, s = run["results"], run["setup"]
        w, d = r["wakeup_latency_ns"], r["loop_duration_ns"]
        lines.append(
            f"| {label} | {'prio ' + str(s['priority']) if s['sched_fifo'] else 'no'} | "
            f"{'cpu ' + str(s['cpu']) if s['pinned'] else 'no'} | "
            f"{'yes' if s['memory_locked'] else 'no'} | {w['count']} | {us(w['p50']):.1f} | "
            f"{us(w['p99']):.1f} | {us(w['p99_9']):.1f} | {us(w['max']):.1f} | "
            f"{us(d['max']):.1f} | {r['overruns']} | "
            f"{r['minor_faults_after_warmup']}/{r['major_faults_after_warmup']} |"
        )
    lines += [
        "",
        "## Against the PREEMPT_RT targets (PLAN.md M1)",
        "",
        "Targets: max < 100 µs and p99.9 < 50 µs, **on a PREEMPT_RT kernel**. "
        "This machine is not one, so the targets are not applicable here; the measured values "
        "are listed for reference only and need a PREEMPT_RT machine to be judged.",
        "",
        "| scenario | p99.9 µs (target < 50) | verdict | max µs (target < 100) | verdict |",
        "|---|---|---|---|---|",
    ]
    for _key, label, run in runs:
        w = run["results"]["wakeup_latency_ns"]
        lines.append(
            f"| {label} | {us(w['p99_9']):.1f} | {verdict(us(w['p99_9']), TARGET_P999_US, rt_kernel)}"
            f" | {us(w['max']):.1f} | {verdict(us(w['max']), TARGET_MAX_US, rt_kernel)} |"
        )
    lines += ["", "## Load during each run", ""]
    for _key, label, run in runs:
        load_info = run["load"]
        detail = {
            "none": "no extra load",
            "stress-ng": f"`{load_info.get('command', '')}`",
            "tcp_loopback_request_reply": (
                f"{load_info.get('pairs')} client/echo thread pairs, "
                f"{load_info.get('round_trips_per_s', 0):,.0f} round trips/s"
            ),
        }[load_info["type"]]
        lines.append(
            f"- {label}: {detail}; loadavg {load_info['loadavg_start']} → {load_info['loadavg_end']}"
        )
    lines += ["", "![wake-up latency tail](jitter_ccdf.png)", ""]
    (directory / "summary.md").write_text("\n".join(lines))


def ccdf(buckets, total):
    """Points (x_us, fraction of samples >= x) at each bucket's lower edge."""
    xs, ys = [], []
    remaining = total
    for lower, _upper, count in buckets:
        xs.append(max(us(lower), 0.1))
        ys.append(remaining / total)
        remaining -= count
    return xs, ys


def plot(directory, runs):
    fig, ax = plt.subplots(figsize=(8, 4.8), dpi=150)
    fig.patch.set_facecolor("#ffffff")
    lowest = 1.0
    for i, (_key, label, run) in enumerate(runs):
        buckets = run["wakeup_latency_buckets"]
        total = sum(b[2] for b in buckets)
        xs, ys = ccdf(buckets, total)
        w = run["results"]["wakeup_latency_ns"]
        # Identity is carried by the legend text and the dash pattern, not by colour alone; the
        # max goes in the legend because the tails all end in the same corner.
        ax.step(xs, ys, where="post", color=COLORS[i], linestyle=DASHES[i], linewidth=2,
                label=f"{label}: p99.9 {us(w['p99_9']):,.0f} µs, max {us(w['max']):,.0f} µs")
        lowest = min(lowest, ys[-1])
    for target, name in ((TARGET_P999_US, "p99.9 target 50 µs"), (TARGET_MAX_US, "max target 100 µs")):
        ax.axvline(target, color=AXIS, linewidth=1, linestyle=":")
        ax.text(target * 1.05, 0.03, name + " (PREEMPT_RT only)", fontsize=7, color=INK2,
                rotation=90, ha="left", va="bottom", transform=ax.get_xaxis_transform())
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("wake-up latency (µs, log)", color=INK2)
    ax.set_ylabel("fraction of cycles ≥ latency (log)", color=INK2)
    env = runs[0][2]["environment"]
    kernel = env["uname_a"].split()[2]
    title = "RT loop wake-up latency tail, 1 kHz"
    kind = "PREEMPT_RT" if env["preempt_rt_kernel"] else "NOT real-time"
    sub = f"kernel {kernel} — {kind}"
    ax.set_title(f"{title}\n{sub}", fontsize=10, color=INK, loc="left")
    ax.grid(True, which="major", color=GRID, linewidth=0.6)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.legend(frameon=False, fontsize=8, labelcolor=INK, loc="upper right")
    xmax = max(us(r[2]["results"]["wakeup_latency_ns"]["max"]) for r in runs)
    ax.set_xlim(left=1, right=xmax * 2)
    ax.set_ylim(bottom=lowest / 3, top=1.5)
    fig.tight_layout()
    fig.savefig(directory / "jitter_ccdf.png")


def main():
    directory = Path(sys.argv[1] if len(sys.argv) > 1 else "docs/results/jitter")
    runs = load(directory)
    write_summary(directory, runs)
    plot(directory, runs)
    print((directory / "summary.md").read_text())


if __name__ == "__main__":
    main()
