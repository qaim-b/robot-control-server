#!/usr/bin/env bash
# M5 acceptance run: the whole kitchen job over the API, on several seeds, pipelined and not.
# Run inside the dev container after building the release preset:
#   scripts/dev.sh "cmake --preset release && cmake --build --preset release \
#                   --target rcs_plant rcs_server && bench/jobs/run_m5.sh"
#   bench/jobs/run_m5.sh [seeds=10] [modes="pipelined sequential"]
# Per seed and mode: a fresh rcs_plant (--seed S, eight items) and rcs_server (--driver shm, the
# same seed), then bench/jobs/job_client.py sends RunJob for all eight items, pinging every
# 20 ms, and waits for the end. Environment overrides: RCS_BUILD_ROOT, SERVER_CPU, PLANT_CPU,
# PRIORITY, TOLERANCE (stale cycles bridged on both sides), OUT (raw outputs; default under
# /ws/build, not the repo). Writes the raw outputs to $OUT and then runs summarize_m5.py, which
# writes docs/results/m5_*.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

seeds="${1:-10}"
modes="${2:-pipelined sequential}"
build_root="${RCS_BUILD_ROOT:-/ws/build/robot-control-server}"
release="$build_root/release"
server_cpu="${SERVER_CPU:-2}"
plant_cpu="${PLANT_CPU:-4}"
priority="${PRIORITY:-80}"
tolerance="${TOLERANCE:-100}"
out="${OUT:-$build_root/m5_runs}"
plant_bin="$release/apps/rcs_plant/rcs_plant"
server_bin="$release/apps/rcs_server/rcs_server"
mkdir -p "$out"
rm -f "$out"/*.json "$out"/*.jsonl "$out"/*.txt

commit="${RCS_COMMIT:-$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)}"
{
  echo "M5 job pipeline results. NOT a real-time measurement: WSL2 kernel (no PREEMPT_RT), Docker,"
  echo "shared with other workloads. Overruns and stale plant cycles below are this VM's stalls."
  echo
  echo "uname -a: $(uname -a)"
  echo "PREEMPT_RT kernel: $( [ -e /sys/kernel/realtime ] && cat /sys/kernel/realtime || echo 'no (/sys/kernel/realtime absent)')"
  echo "nproc: $(nproc)"
  lscpu | grep -E 'Model name|Thread\(s\) per core|Hypervisor vendor' | sed 's/  */ /g'
  echo "RLIMIT_RTPRIO: $(ulimit -r)  RLIMIT_MEMLOCK: $(ulimit -l)"
  echo "load average at start: $(cat /proc/loadavg)"
  echo "commit: $commit"
  echo "build: $("$server_bin" --version)"
  echo "server cpu ${server_cpu}, plant cpu ${plant_cpu}, SCHED_FIFO priority ${priority}"
  echo "stale tolerance ${tolerance} cycles (server --stale-tolerance, plant --server-tolerance)"
  echo "seeds 0..$((seeds - 1)), modes: ${modes}; eight items per kitchen; client pings every 20 ms"
} > "$out/environment.txt"
cat "$out/environment.txt"

for ((seed = 0; seed < seeds; ++seed)); do
  for mode in $modes; do
    tag="${mode}_seed${seed}"
    shm="/rcs_m5_$$"
    extra=()
    [ "$mode" = "sequential" ] && extra=(--no-pipeline)
    load_before="$(cat /proc/loadavg)"
    "$plant_bin" --shm "$shm" --seed "$seed" --boxes 8 --priority "$priority" --cpu "$plant_cpu" \
      --server-tolerance "$tolerance" --unlink --stats-out "$out/plant_$tag.json" \
      --status-every-s 0 > "$out/plant_$tag.txt" 2>&1 &
    plant=$!
    for _ in $(seq 1 200); do [ -e "/dev/shm$shm" ] && break; sleep 0.05; done
    rm -f "$out/ready_$tag"
    "$server_bin" --driver shm --shm "$shm" --seed "$seed" --items 8 "${extra[@]}" \
      --priority "$priority" --cpu "$server_cpu" --stale-tolerance "$tolerance" \
      --api-router tcp://127.0.0.1:5555 --api-pub tcp://127.0.0.1:5556 --metrics-port -1 \
      --job-report "$out/jobs_$tag.jsonl" --ready-file "$out/ready_$tag" --quiet \
      > "$out/server_$tag.txt" 2>&1 &
    server=$!
    for _ in $(seq 1 400); do [ -s "$out/ready_$tag" ] && grep -q '^pub=' "$out/ready_$tag" && break; sleep 0.05; done
    status=0
    python3 bench/jobs/job_client.py --items all --timeout 300 --ping-ms 20 \
      --out "$out/client_$tag.json" > /dev/null || status=$?
    kill -TERM "$server" 2>/dev/null || true
    wait "$server" || true
    kill -INT "$plant" 2>/dev/null || true
    wait "$plant" || true
    rm -f "$out/ready_$tag"
    echo "{\"tag\": \"$tag\", \"seed\": $seed, \"mode\": \"$mode\", \"client_exit\": $status, \"load_before\": \"$load_before\", \"load_after\": \"$(cat /proc/loadavg)\"}" \
      > "$out/run_$tag.json"
    echo "=== $tag: client exit $status; $(grep -h '"outcome"' "$out/jobs_$tag.jsonl" 2>/dev/null | python3 -c 'import json,sys; [print(j["outcome"], "first motion", j["command_to_first_motion_s"], "s, job", j["job_s"], "s, gaps", j["gap_total_s"], "s, overruns", j["overruns"]) for j in map(json.loads, sys.stdin)]')"
  done
done
echo "load average at end: $(cat /proc/loadavg)" >> "$out/environment.txt"

python3 bench/jobs/summarize_m5.py "$out" docs/results
