#!/usr/bin/env bash
# M2 acceptance run: SpscRing vs mutex + std::queue (throughput and hand-off latency), plus the
# uncontended per-operation micro-benchmarks. Release build:
#   scripts/dev.sh "cmake --preset release && cmake --build --preset release && bench/lockfree/run_queue_compare.sh"
# Writes docs/results/lockfree/{queue_compare.json,micro_bm.json,queue_compare.png,queue_compare.md}.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

out="${1:-docs/results/lockfree}"
build="${BUILD_DIR:-/ws/build/robot-control-server/release}"
mkdir -p "$out"

"$build/bench/lockfree/rcs_bench_queues" --items 20000000 --runs 5 --latency-msgs 1000000 \
  --spacing-ns 2000 --capacity 1024 --producer-cpu 2 --consumer-cpu 4 --out "$out/queue_compare.json"

"$build/bench/lockfree/rcs_bench_lockfree_micro" --benchmark_repetitions=5 \
  --benchmark_report_aggregates_only=true --benchmark_min_time=0.2s \
  --benchmark_format=console --benchmark_out_format=json --benchmark_out="$out/micro_bm.json"

python3 bench/lockfree/plot_queue_compare.py "$out"
