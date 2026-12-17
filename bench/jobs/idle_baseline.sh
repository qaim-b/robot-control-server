#!/usr/bin/env bash
# Baseline for the M5 overrun counts: the same plant + server as bench/jobs/run_m5.sh (release,
# SCHED_FIFO 80, CPUs 2 and 4), but no job: the server holds the arm in Idle for the length of
# one kitchen job. Whatever overruns happen here are the machine's, not the job pipeline's.
#   bench/jobs/idle_baseline.sh [runs=3] [seconds=42]
# Writes docs/results/m5_idle_baseline.txt.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

runs="${1:-3}"
seconds="${2:-42}"
build_root="${RCS_BUILD_ROOT:-/ws/build/robot-control-server}"
release="$build_root/release"
out="docs/results/m5_idle_baseline.txt"
tmp="$(mktemp -d)"
{
  echo "M5 idle baseline: rcs_plant + rcs_server (--driver shm, job pipeline loaded, API up), no"
  echo "client, ${seconds} s per run. Same settings as bench/jobs/run_m5.sh. WSL2, no PREEMPT_RT."
  echo "commit: ${RCS_COMMIT:-$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)}"
  echo
} > "$out"
for ((i = 0; i < runs; ++i)); do
  shm="/rcs_m5_idle_$$"
  echo "run $i: load average before: $(cat /proc/loadavg)" >> "$out"
  "$release/apps/rcs_plant/rcs_plant" --shm "$shm" --seed 0 --boxes 8 --priority 80 --cpu 4 \
    --server-tolerance 100 --unlink --status-every-s 0 > "$tmp/plant.txt" 2>&1 &
  plant=$!
  for _ in $(seq 1 200); do [ -e "/dev/shm$shm" ] && break; sleep 0.05; done
  "$release/apps/rcs_server/rcs_server" --driver shm --shm "$shm" --seed 0 --items 8 \
    --priority 80 --cpu 2 --stale-tolerance 100 --api-router tcp://127.0.0.1:5555 \
    --api-pub tcp://127.0.0.1:5556 --metrics-port -1 --duration-s "$seconds" --quiet \
    > "$tmp/server.txt" 2>&1 || true
  kill -INT "$plant" 2>/dev/null || true
  wait "$plant" || true
  grep -E '^final' "$tmp/server.txt" | sed "s/^/run $i server: /" >> "$out"
  grep -E '^final' "$tmp/plant.txt" | sed "s/^/run $i plant: /" >> "$out"
done
echo "load average at end: $(cat /proc/loadavg)" >> "$out"
rm -f "$tmp/plant.txt" "$tmp/server.txt"
rmdir "$tmp"
cat "$out"
