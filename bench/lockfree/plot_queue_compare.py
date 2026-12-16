#!/usr/bin/env python3
"""Plot and tabulate rcs_bench_queues output (SpscRing vs mutex + std::queue).

Usage: python3 bench/lockfree/plot_queue_compare.py docs/results/lockfree
Reads queue_compare.json (and micro_bm.json if present); writes queue_compare.png and
queue_compare.md.
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

IMPLS = [("spsc_ring", "SPSC ring (lock-free)"), ("mutex_std_queue", "mutex + std::queue")]
# Categorical slots 1-2 (blue, orange). Orange is < 3:1 on white, so bars carry direct value
# labels / hatching and queue_compare.md is the table view.
COLORS = ["#257de0", "#f47230"]
HATCH = [None, "//"]
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
PCTS = [("p50", "p50"), ("p99", "p99"), ("p99_9", "p99.9")]


def style(ax):
    ax.grid(True, axis="y", which="major", color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=8)


def plot(directory, data):
    res = data["results"]
    cfg = data["config"]
    fig, (left, right) = plt.subplots(1, 2, figsize=(9, 4.2), dpi=150,
                                      gridspec_kw={"width_ratios": [1, 1.6]})
    fig.patch.set_facecolor("#ffffff")

    # Left: throughput, median of the runs with min-max whiskers.
    for i, (key, label) in enumerate(IMPLS):
        t = res[key]["throughput_msgs_per_s"]
        med = t["median"] / 1e6
        left.bar(i, med, width=0.6, color=COLORS[i], hatch=HATCH[i], edgecolor="#ffffff",
                 linewidth=2)
        left.errorbar(i, med, yerr=[[med - t["min"] / 1e6], [t["max"] / 1e6 - med]],
                      color=INK2, capsize=4, linewidth=1)
        left.annotate(f"{med:.1f}", xy=(i, t["max"] / 1e6), xytext=(0, 4),
                      textcoords="offset points", ha="center", va="bottom", fontsize=9, color=INK)
    left.set_xticks(range(len(IMPLS)), [label for _k, label in IMPLS], fontsize=8, color=INK2)
    left.set_ylabel("million messages / s", color=INK2, fontsize=9)
    left.set_title(f"Throughput (median of {cfg['throughput_runs']} runs)", fontsize=10,
                   color=INK, loc="left")
    style(left)

    # Right: hand-off latency percentiles, log scale.
    width = 0.38
    for i, (key, label) in enumerate(IMPLS):
        lat = res[key]["latency_ns"]
        xs = [j + (i - 0.5) * width for j in range(len(PCTS))]
        ys = [lat[k] for k, _n in PCTS]
        right.bar(xs, ys, width=width, color=COLORS[i], hatch=HATCH[i], edgecolor="#ffffff",
                  linewidth=2, label=label)
        p99_index = 1
        right.text(xs[p99_index], ys[p99_index] * 1.08, f"{ys[p99_index]:,} ns", ha="center",
                   va="bottom", fontsize=8, color=INK)
    right.set_yscale("log")
    right.set_xticks(range(len(PCTS)), [name for _k, name in PCTS], fontsize=9, color=INK2)
    right.set_ylabel("one-way hand-off latency (ns, log)", color=INK2, fontsize=9)
    right.set_title(f"Latency, 1 message every {cfg['latency_spacing_ns']} ns", fontsize=10,
                    color=INK, loc="left")
    right.legend(frameon=False, fontsize=8, labelcolor=INK2, loc="upper left")
    style(right)

    env = data["environment"]
    fig.suptitle(
        f"SPSC ring vs mutex + std::queue — {cfg['message_bytes']}-byte messages, capacity "
        f"{cfg['capacity']}, producer CPU {cfg['producer_cpu']} → consumer CPU "
        f"{cfg['consumer_cpu']}\n{env['cpu_model']}, kernel {env['uname_a'].split()[2]}",
        fontsize=8, color=INK2, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(directory / "queue_compare.png")


def micro_rows(directory):
    path = directory / "micro_bm.json"
    if not path.exists():
        return []
    rows = []
    for b in json.loads(path.read_text())["benchmarks"]:
        if b.get("aggregate_name") == "median":
            rows.append(f"| `{b['run_name']}` | {b['real_time']:.1f} |")
    return rows


def table(directory, data):
    res, cfg, env = data["results"], data["config"], data["environment"]
    lines = [
        "# M2: SPSC ring vs mutex + std::queue",
        "",
        f"- kernel (`uname -a`): `{env['uname_a']}` (not PREEMPT_RT)",
        f"- CPU: {env['cpu_model']}; build: {data['build']['compiler']} {data['build']['build_type']}",
        f"- {cfg['message_bytes']}-byte messages, capacity {cfg['capacity']}, producer pinned to "
        f"CPU {cfg['producer_cpu']}, consumer to CPU {cfg['consumer_cpu']} (different physical "
        "cores)",
        f"- throughput: {cfg['throughput_items_per_run']:,} messages per run, "
        f"{cfg['throughput_runs']} runs; latency: {cfg['latency_messages']:,} messages, one every "
        f"{cfg['latency_spacing_ns']} ns, stamped before try_push, measured after try_pop",
        f"- every message arrived in order: **{data['all_messages_in_order']}**",
        "",
        "| queue | throughput median (M msg/s) | min–max | latency p50 ns | p99 ns | p99.9 ns "
        "| max ns |",
        "|---|---|---|---|---|---|---|",
    ]
    for key, label in IMPLS:
        t, lat = res[key]["throughput_msgs_per_s"], res[key]["latency_ns"]
        lines.append(
            f"| {label} | {t['median'] / 1e6:.2f} | {t['min'] / 1e6:.2f}–{t['max'] / 1e6:.2f} | "
            f"{lat['p50']:,} | {lat['p99']:,} | {lat['p99_9']:,} | {lat['max']:,} |"
        )
    s, m = res["spsc_ring"], res["mutex_std_queue"]
    lines += [
        "",
        f"Ratios: throughput ×{s['throughput_msgs_per_s']['median'] / m['throughput_msgs_per_s']['median']:.1f}, "
        f"p99 latency ×{m['latency_ns']['p99'] / max(s['latency_ns']['p99'], 1):.1f} lower with the SPSC ring.",
        "",
        "Latency percentiles are histogram upper bounds (≤ 3.1 % over-estimate); max is exact. "
        "Non-RT kernel: the max column includes hypervisor and scheduler noise.",
        "",
    ]
    micro = micro_rows(directory)
    if micro:
        lines += [
            "## Uncontended cost per operation (Google Benchmark, one thread, median of 5)",
            "",
            "| benchmark | ns per iteration |",
            "|---|---|",
            *micro,
            "",
            "`PushPop` = one push + one pop; `SnapshotStoreLoad` = one locked store + one locked "
            "load of a 160-byte arm state; the seqlock rows are one store or one load of the same "
            "state.",
            "",
        ]
    lines += ["![SPSC vs mutex queue](queue_compare.png)", ""]
    (directory / "queue_compare.md").write_text("\n".join(lines))


def main():
    directory = Path(sys.argv[1] if len(sys.argv) > 1 else "docs/results/lockfree")
    data = json.loads((directory / "queue_compare.json").read_text())
    plot(directory, data)
    table(directory, data)
    print((directory / "queue_compare.md").read_text())


if __name__ == "__main__":
    main()
