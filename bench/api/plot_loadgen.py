#!/usr/bin/env python3
"""Summarise and plot the rcs_loadgen results.

Reads docs/results/m4_loadgen_*.json (written by bench/api/run_loadgen.sh) and writes
  m4_loadgen.csv  one row per run (the table view of the plot)
  m4_loadgen.png  response-time percentile curves, one line per run

    python3 bench/api/plot_loadgen.py docs/results
"""
import csv
import math
import json
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter, LogLocator  # noqa: E402

# Validated categorical palette, fixed slot order (light mode; see the dataviz reference palette).
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600"]
TEXT = "#191919"
TEXT_2 = "#666666"
GRID = "#e6e6e6"

ORDER = ["getstate_1000", "mixed_1000", "getstate_10000", "mixed_10000"]
NAMES = {
    "getstate_1000": "GetState, 1k req/s",
    "mixed_1000": "mixed, 1k req/s",
    "getstate_10000": "GetState, 10k req/s",
    "mixed_10000": "mixed, 10k req/s",
}


def main(out_dir: str) -> None:
    out = pathlib.Path(out_dir)
    runs = {}
    for p in sorted(out.glob("m4_loadgen_*.json")):
        d = json.loads(p.read_text())
        runs[d["label"]] = d
    labels = [l for l in ORDER if l in runs] + [l for l in runs if l not in ORDER]
    if not labels:
        sys.exit(f"no m4_loadgen_*.json in {out}")

    with open(out / "m4_loadgen.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["label", "mix", "clients", "target_rate", "offered_rate", "achieved_rate",
                    "replies_measured", "lost", "send_failures",
                    "resp_p50_us", "resp_p99_us", "resp_p99.9_us", "resp_max_us",
                    "svc_p50_us", "svc_p99_us", "svc_p99.9_us", "reply_codes"])
        for l in labels:
            d = runs[l]
            r, s = d["response_us"], d["service_us"]
            w.writerow([l, d["mix"], d["clients"], d["target_rate"], d["offered_rate"],
                        d["achieved_rate"], d["replies_measured"], d["lost"], d["send_failures"],
                        r["p50"], r["p99"], r["p99.9"], r["max"], s["p50"], s["p99"], s["p99.9"],
                        " ".join(f"{k}={v}" for k, v in d["reply_codes"].items())])

    # Percentile curve: x = percentile on a "nines" scale (1 / (1 - p)), y = latency (log).
    fig, ax = plt.subplots(figsize=(8.0, 4.8), dpi=150)
    ends = []  # (log10 y of the line end, x of the line end, name)
    for i, l in enumerate(labels):
        pts = [(p, us) for p, us in runs[l]["response_percentile_curve_us"] if p < 100.0]
        xs = [1.0 / (1.0 - p / 100.0) for p, _ in pts]
        ys = [max(us, 1e-3) for _, us in pts]
        color = SERIES[i % len(SERIES)]
        ax.plot(xs, ys, color=color, linewidth=2, solid_joinstyle="round",
                solid_capstyle="round", label=NAMES.get(l, l))
        ends.append((math.log10(ys[-1]), xs[-1], NAMES.get(l, l)))
    ax.set_xscale("log")
    ax.set_yscale("log")
    # Direct labels at the line ends (names only; the numbers are in m4_loadgen.csv), pushed
    # apart vertically so that ends which finish close together do not overprint.
    min_gap = 0.09  # decades, about one 8 pt text line at this figure size
    ends.sort()
    placed = []
    for ly, _, _ in ends:
        placed.append(max(ly, placed[-1] + min_gap) if placed else ly)
    for (ly, x, name), py in zip(ends, placed):
        ax.annotate(name, xy=(x, 10**ly), xytext=(x * 1.25, 10**py), textcoords="data",
                    va="center", fontsize=8, color=TEXT, annotation_clip=False)
    ticks = [1, 2, 10, 100, 1000, 10000, 100000]
    names = ["0%", "50%", "90%", "99%", "99.9%", "99.99%", "99.999%"]
    ax.set_xticks(ticks)
    ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _: dict(zip(ticks, names)).get(x, "")))
    ax.xaxis.set_minor_locator(LogLocator(subs=[]))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda y, _: f"{y:g}"))
    ax.set_xlim(1, max(ticks) * 1.2)
    ax.set_xlabel("percentile", color=TEXT_2)
    ax.set_ylabel("response time [µs]  (scheduled send → reply)", color=TEXT_2)
    host = runs[labels[0]]["host"]
    clients = runs[labels[0]]["clients"]
    ax.set_title(f"rcs API request latency, {clients} DEALER clients, open loop "
                 f"(rcs_api_demo, stub backend)", color=TEXT, fontsize=10, loc="left")
    ax.text(0.0, -0.17, f"{host['uname'][:110]}", transform=ax.transAxes, fontsize=6,
            color=TEXT_2)
    ax.grid(True, which="major", color=GRID, linewidth=1, linestyle="-")
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=TEXT_2, labelsize=8)
    ax.legend(frameon=False, fontsize=8, loc="upper left", labelcolor=TEXT)
    fig.subplots_adjust(right=0.78, bottom=0.17)
    fig.savefig(out / "m4_loadgen.png")
    print(f"wrote {out / 'm4_loadgen.csv'} and {out / 'm4_loadgen.png'}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "docs/results")
