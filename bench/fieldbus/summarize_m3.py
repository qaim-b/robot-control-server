#!/usr/bin/env python3
"""Summarise the M3 fieldbus results: m3_summary.md (tables, PASS/FAIL) and m3_rtt_ccdf.png.

Usage: python3 bench/fieldbus/summarize_m3.py docs/results
Reads <dir>/m3_{rtt,rtt_plant,faults,stress_processes,stress_tsan}.json and m3_environment.txt,
all written by bench/fieldbus/run_m3.sh. Missing files are reported as "not run".
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# Categorical slots 1-4 (blue, orange, aqua, yellow) in fixed order; slots 2-4 are < 3:1 on
# white, so every line is direct-labelled and dashed, and m3_summary.md is the table view.
COLORS = ["#257de0", "#f47230", "#00b894", "#f2a600"]
DASHES = ["-", "--", "-.", ":"]
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
SEGMENTS = [
    ("round_trip", "round trip (server write -> server read)"),
    ("to_plant", "server write -> plant read"),
    ("plant_step", "plant read -> plant write (step)"),
    ("to_server", "plant write -> server read"),
]
LIMIT_CYCLES = 3


def load(directory, name):
    path = directory / name
    return json.loads(path.read_text()) if path.exists() else None


def us(ns):
    return ns / 1000.0


def verdict(ok):
    return "**PASS**" if ok else "**FAIL**"


def pct_row(label, p):
    return (f"| {label} | {p['count']} | {us(p['p50']):.1f} | {us(p['p90']):.1f} | "
            f"{us(p['p99']):.1f} | {us(p['p99_9']):.1f} | {us(p['max']):.1f} |")


def rtt_section(rtt, plant):
    lines = ["## 1. Round trip over the process image (60 s run)", ""]
    if rtt is None:
        return lines + ["Not run.", ""]
    link = rtt["link"]
    reads = rtt["read_results"]
    total_reads = sum(reads.values())
    streaks = link["stale_streaks_1_to_8plus"][0]
    rt_cycles = link["round_trip_cycles_1_to_6plus"][0]
    minutes = rtt["duration_s"] / 60.0
    lines += [
        f"Two processes: `rcs_plant` (MuJoCo UR5e cell, {plant['boxes'] if plant else '?'} boxes, "
        f"1 kHz) and `rcs_fieldbus_rtt` (ShmDriver on a 1 kHz RtThread, velocity sine command). "
        f"Duration {rtt['duration_s']:.1f} s, stale tolerance {rtt['stale_tolerance']} cycle(s). "
        "Latencies are CLOCK_MONOTONIC stamps carried in the messages (same clock in both "
        "processes).",
        "",
        "| segment | samples | p50 µs | p90 µs | p99 µs | p99.9 µs | max µs |",
        "|---|---|---|---|---|---|---|",
    ]
    for key, label in SEGMENTS:
        lines.append(pct_row(label, rtt["latency"][key]["ns"]))
    lines += [
        "",
        "Round trip in whole server cycles (1 = the plant answered the command written in the "
        "previous cycle before this cycle's read):",
        "",
        "| cycles | 1 | 2 | 3 | 4 | 5 | 6+ |",
        "|---|---|---|---|---|---|---|",
        "| samples | " + " | ".join(str(v) for v in rt_cycles) + " |",
        "",
        "Link health (server side):",
        "",
        "| metric | value |",
        "|---|---|",
        f"| reads | {total_reads} |",
    ]
    for key, value in reads.items():
        if value:
            lines.append(f"| read -> `{key}` | {value} ({100.0 * value / max(total_reads, 1):.3f} %) |")
    lines += [
        f"| fresh samples | {link['fresh_samples']} |",
        f"| missed cycles (stale reads) | {link['missed_cycles']} |",
        f"| bridged cycles (stale, within tolerance) | {link['bridged_cycles']} |",
        f"| plant-lost events (stale > tolerance) | {link['plant_lost_events']} "
        f"({link['plant_lost_events'] / max(minutes, 1e-9):.1f} / min) |",
        f"| checksum errors | {link['checksum_errors']} |",
        f"| seqlock retries / busy reads | {link['seqlock_retries']} / {link['busy_reads']} |",
        f"| longest stale streak | {link['max_stale_streak']} cycles |",
        "",
        "Stale streaks (consecutive reads without a new plant sample) and the false plant-lost "
        "trips each tolerance would have produced on this run (a streak longer than the "
        "tolerance trips):",
        "",
        "| streak length | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8+ |",
        "|---|---|---|---|---|---|---|---|---|",
        "| streaks | " + " | ".join(str(v) for v in streaks) + " |",
        "",
        "| tolerance (cycles) | worst-case detection (cycles) | trips on this run | trips / min |",
        "|---|---|---|---|",
    ]
    for tol in range(0, 4):
        trips = sum(streaks[tol:])
        lines.append(f"| {tol} | {tol + 2} | {trips} | {trips / max(minutes, 1e-9):.1f} |")
    srv = rtt["server_rt"]
    lines += [
        "",
        f"Server RT thread: SCHED_FIFO {srv['sched_fifo']} (priority {srv['priority']}), "
        f"pinned {srv['pinned']} (cpu {srv['cpu']}), memory locked {srv['memory_locked']}, "
        f"{srv['overruns']} overruns, {srv['minor_faults_after_warmup']} minor faults after "
        f"warm-up; wake-up latency p99 {us(srv['wakeup_latency_ns']['p99']):.1f} µs, "
        f"max {us(srv['wakeup_latency_ns']['max']):.1f} µs.",
    ]
    if plant:
        pl = plant["link"]
        lines += [
            "",
            f"Plant RT thread (`m3_rtt_plant.json`): SCHED_FIFO {plant['sched_fifo']}, pinned "
            f"{plant['pinned']}, memory locked {plant['memory_locked']}, {plant['cycles']} cycles, "
            f"{plant['overruns']} overruns, {plant['minor_faults_after_warmup']} minor faults after "
            f"warm-up; wake-up latency p99 {us(plant['wakeup_latency_ns']['p99']):.1f} µs, max "
            f"{us(plant['wakeup_latency_ns']['max']):.1f} µs; step (read + MuJoCo + write) p50 "
            f"{us(plant['cycle_duration_ns']['p50']):.1f} µs, p99 "
            f"{us(plant['cycle_duration_ns']['p99']):.1f} µs, max "
            f"{us(plant['cycle_duration_ns']['max']):.1f} µs. Server-command timeouts (brake "
            f"engagements): {pl['server_timeouts']} ({plant['brake_engagements']}); checksum "
            f"errors {pl['checksum_errors']}; MuJoCo warnings {plant['mujoco_warnings']}.",
        ]
    return lines + [""]


def faults_section(faults):
    lines = ["## 2. Kill tests (SIGKILL)", ""]
    if faults is None:
        return lines + ["Not run.", ""], []
    checks = []
    for key, title, unit in [
        ("plant_kill", "Kill the plant: the server raises a fault", "server"),
        ("server_kill", "Kill the server: the plant applies its brake", "plant"),
    ]:
        exp = faults.get(key)
        if exp is None:
            continue
        runs = exp["runs"]
        good = [r for r in runs if not r["error"]]
        hist = exp["cycles_after_kill_histogram_0_to_5plus"][0]
        ok = exp["result"] == "PASS"
        checks.append((title + f" within {LIMIT_CYCLES} cycles",
                       f"max {exp['max_cycles_after_kill']} cycles over {exp['trials']} trials "
                       f"({exp['passed']} passed)", ok))
        ms = sorted(r["fault_after_kill_ms" if key == "plant_kill" else "brake_after_kill_ms"]
                    for r in good)
        lines += [
            f"### {title}",
            "",
            f"{exp['check']}. Counted in {unit} cycles that started after the kill, the "
            "detecting cycle included.",
            "",
            "| cycles after kill | 0 | 1 | 2 | 3 | 4 | 5+ |",
            "|---|---|---|---|---|---|---|",
            "| trials | " + " | ".join(str(v) for v in hist) + " |",
            "",
            f"Result: {verdict(ok)}: max {exp['max_cycles_after_kill']} cycles, "
            f"{exp['passed']}/{exp['trials']} trials within {LIMIT_CYCLES}.",
        ]
        if ms:
            lines.append(f"Time from the kill to the detecting cycle: min {ms[0]:.2f} ms, median "
                         f"{ms[len(ms) // 2]:.2f} ms, max {ms[-1]:.2f} ms.")
        if key == "plant_kill":
            false = sum(r.get("false_faults_before_kill", 0) for r in runs)
            codes = sorted({r["fault_code"] for r in good})
            lines.append(f"Fault code(s): {', '.join(codes) or '-'}; driver read after the kill: "
                         f"{', '.join(sorted({r['driver_last_read'] for r in good})) or '-'}. "
                         f"False plant-lost faults (VM stalls) reset before a kill: {false}.")
        else:
            stops = sorted(r["stop_time_ms"] for r in good)
            dist = sorted(r["stop_distance_rad"] for r in good)
            complete = sum(1 for r in good if r["complete_observation"])
            if stops:
                lines.append(
                    f"Brake to standstill (|qd| < 0.01 rad/s) from {faults['jog_speed_rad_s']} "
                    f"rad/s: {stops[0]:.1f}-{stops[-1]:.1f} ms, joint-0 travel "
                    f"{dist[0] * 1000:.2f}-{dist[-1] * 1000:.2f} mrad. Observer saw every plant "
                    f"cycle around the kill in {complete}/{len(good)} trials (else the count is "
                    "conservative).")
        discarded = exp.get("discarded_attempts_by_reason", {})
        if discarded:
            lines.append(
                f"Attempts repeated because they were not a valid measurement of the kill "
                f"({exp['discarded_attempts']} in total): "
                + "; ".join(f"{reason}: {count}" for reason, count in sorted(discarded.items()))
                + ". An attempt is valid only if the link was healthy in the last cycle before "
                "the kill, `kill()` returned within 500 µs, and the victim published nothing "
                "after the detection.")
        errors = [r["error"] for r in runs if r["error"]]
        if errors:
            lines.append("Trial errors: " + "; ".join(sorted(set(errors))) + ".")
        lines.append("")
    return lines, checks


def stress_section(processes, tsan):
    lines = ["## 3. Torn reads", ""]
    checks = []
    for data, title in [(tsan, "two threads, one process, ThreadSanitizer"),
                        (processes, "writer process + reader processes, checksums")]:
        if data is None:
            lines += [f"- {title}: not run", ""]
            continue
        build = data["build"]
        san = build["sanitizers"] or "none"
        ok = data["ok"] and data["torn_or_bad_reads"] == 0
        if "two threads" in title:
            ok = ok and "thread" in san
        loads = sum(r["loads"] for r in data["reader_results"])
        checks.append((f"No torn reads: {title}",
                       f"{data['messages']:,} messages, {loads:,} reads, "
                       f"{data['torn_or_bad_reads']} torn/bad", ok))
        lines += [
            f"### {title}",
            "",
            f"{data['messages']:,} messages of {data['message_bytes']} B, {data['readers']} "
            f"readers, {data['elapsed_s']:.1f} s, build {build['build_type']} "
            f"({build['compiler']}, sanitizers: {san}). Result: {verdict(ok)}",
            "",
            "| reader | loads | failed attempts | checksum errors | inconsistent | backwards | "
            "distinct seen | timed out |",
            "|---|---|---|---|---|---|---|---|",
        ]
        for i, r in enumerate(data["reader_results"]):
            lines.append(f"| {i} | {r['loads']} | {r['failed_attempts']} | {r['checksum_errors']} | "
                         f"{r['inconsistent']} | {r['backwards']} | "
                         f"{r['distinct_messages_seen']} | {r['timed_out']} |")
        lines.append("")
    return lines, checks


def plot_ccdf(directory, rtt):
    fig, ax = plt.subplots(figsize=(8.0, 4.6), dpi=150)
    for i, (key, label) in enumerate(SEGMENTS):
        buckets = rtt["latency"][key]["buckets"]
        total = sum(b[2] for b in buckets)
        if total == 0:
            continue
        xs, ys, seen = [], [], 0
        for lower, upper, count in buckets:
            seen += count
            remaining = (total - seen) / total
            if remaining <= 0:
                break
            xs.append(us(upper))
            ys.append(remaining)
        if not xs:
            continue
        ax.step(xs, ys, where="post", color=COLORS[i], linestyle=DASHES[i], linewidth=2,
                label=label)
        ax.annotate(key.replace("_", " "), xy=(xs[-1], ys[-1]), xytext=(4, 0),
                    textcoords="offset points", color=INK, fontsize=8, va="center")
    ax.axvline(1000.0, color=AXIS, linewidth=1)
    ax.annotate("1 period (1 ms)", xy=(1000.0, 1.0), xytext=(4, -10), textcoords="offset points",
                color=INK2, fontsize=8)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("latency (µs, log)", color=INK2)
    ax.set_ylabel("fraction of samples above (log)", color=INK2)
    env = rtt["environment"]
    ax.set_title("M3 fieldbus latency tail, 60 s, two processes over POSIX shm\n"
                 f"NON-RT: {env['uname_a'].split()[2]} (no PREEMPT_RT), shared VM",
                 color=INK, fontsize=10, loc="left")
    ax.grid(True, which="major", color=GRID, linewidth=0.8)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.legend(frameon=False, fontsize=8, labelcolor=INK2, loc="lower left")
    fig.tight_layout()
    fig.savefig(directory / "m3_rtt_ccdf.png")
    plt.close(fig)


def main():
    directory = Path(sys.argv[1] if len(sys.argv) > 1 else "docs/results")
    rtt = load(directory, "m3_rtt.json")
    plant = load(directory, "m3_rtt_plant.json")
    faults = load(directory, "m3_faults.json")
    processes = load(directory, "m3_stress_processes.json")
    tsan = load(directory, "m3_stress_tsan.json")
    env_path = directory / "m3_environment.txt"
    env_text = env_path.read_text().strip() if env_path.exists() else "(m3_environment.txt missing)"

    checks = []
    if rtt is not None:
        checks.append(("Round-trip latency histogram, 60 s run saved",
                       f"{rtt['duration_s']:.1f} s, p99 "
                       f"{us(rtt['latency']['round_trip']['ns']['p99']):.1f} µs, "
                       f"{rtt['link']['checksum_errors']} checksum errors",
                       rtt["duration_s"] >= 59.0 and rtt["link"]["checksum_errors"] == 0))
    fault_lines, fault_checks = faults_section(faults)
    stress_lines, stress_checks = stress_section(processes, tsan)
    checks += fault_checks + stress_checks

    lines = [
        "# M3 results: simulated fieldbus (POSIX shm process image) + MuJoCo plant process",
        "",
        "**Non-real-time measurement.** WSL2 kernel without PREEMPT_RT, inside Docker, on a "
        "laptop shared with other workloads. SCHED_FIFO only orders threads inside the VM; the "
        "hypervisor still deschedules the VM's vCPUs. Latency tails and stale-cycle counts here "
        "describe this environment, not the protocol's limits.",
        "",
        "Generated by `bench/fieldbus/summarize_m3.py` from the JSON files next to it.",
        "",
        "| check | measured | result |",
        "|---|---|---|",
    ]
    for name, measured, ok in checks:
        lines.append(f"| {name} | {measured} | {verdict(ok)} |")
    lines += ["", "```", env_text, "```", ""]
    lines += rtt_section(rtt, plant)
    if rtt is not None:
        plot_ccdf(directory, rtt)
        lines += ["![latency CCDF](m3_rtt_ccdf.png)", ""]
    lines += fault_lines + stress_lines
    (directory / "m3_summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[:12 + len(checks)]))


if __name__ == "__main__":
    main()
