#!/usr/bin/env bash
# M1 acceptance run: wake-up latency of the 1 kHz RT loop under idle, CPU stress and API flood.
# Run inside the dev container after building the release preset:
#   scripts/dev.sh "cmake --preset release && cmake --build --preset release && bench/jitter/run_jitter.sh"
#   bench/jitter/run_jitter.sh [duration_s=60] [out_dir=docs/results/jitter]
# Writes <out>/{idle,cpu,flood}.json, environment.txt, summary.md and jitter_ccdf.png.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

duration="${1:-60}"
out="${2:-docs/results/jitter}"
bin="${JITTER_BIN:-/ws/build/robot-control-server/release/bench/jitter/rcs_bench_jitter}"
cpu="${JITTER_CPU:-2}"
priority="${JITTER_PRIORITY:-80}"
mkdir -p "$out"

commit="$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)"
{
  echo "uname -a: $(uname -a)"
  echo "PREEMPT_RT kernel: $( [ -e /sys/kernel/realtime ] && cat /sys/kernel/realtime || echo 'no (/sys/kernel/realtime absent)')"
  echo "nproc: $(nproc)"
  lscpu | grep -E 'Model name|Thread\(s\) per core|Hypervisor vendor' | sed 's/  */ /g'
  echo "sched_rt_runtime_us: $(cat /proc/sys/kernel/sched_rt_runtime_us)"
  echo "RLIMIT_RTPRIO: $(ulimit -r)  RLIMIT_MEMLOCK: $(ulimit -l)"
  echo "stress-ng: $(stress-ng --version 2>&1 | head -1)"
  echo "binary: $bin ($("$bin" --help >/dev/null 2>&1 && echo ok))"
  echo "commit: $commit"
  echo "duration per scenario: ${duration}s, RT cpu ${cpu}, SCHED_FIFO priority ${priority}"
} > "$out/environment.txt"
cat "$out/environment.txt"

for scenario in idle cpu flood; do
  echo "=== scenario: $scenario (${duration}s)"
  "$bin" --scenario "$scenario" --duration-s "$duration" --cpu "$cpu" --priority "$priority" \
         --out "$out/$scenario.json"
done

python3 bench/jitter/summarize_jitter.py "$out"
