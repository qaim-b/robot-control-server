#!/usr/bin/env bash
# M3 acceptance run: fieldbus round trip (60 s), SIGKILL fault tests, torn-read stress.
# Run inside the dev container after building the release and tsan presets:
#   scripts/dev.sh "cmake --preset release && cmake --build --preset release && \
#                   cmake --preset tsan && cmake --build --preset tsan && bench/fieldbus/run_m3.sh"
#   bench/fieldbus/run_m3.sh [rtt_duration_s=60] [fault_trials=20]
# Environment overrides: RCS_BUILD_ROOT, SERVER_CPU, PLANT_CPU, PRIORITY, BOXES, STRESS_MESSAGES,
# TSAN_MESSAGES. Writes docs/results/m3_*: environment.txt, rtt.json, rtt_plant.json,
# faults.json, stress_processes.json, stress_tsan.json, summary.md, rtt_hist.png.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

duration="${1:-60}"
trials="${2:-20}"
build_root="${RCS_BUILD_ROOT:-/ws/build/robot-control-server}"
release="$build_root/release"
tsan="$build_root/tsan"
server_cpu="${SERVER_CPU:-2}"
plant_cpu="${PLANT_CPU:-4}"
priority="${PRIORITY:-80}"
boxes="${BOXES:-12}"
stress_messages="${STRESS_MESSAGES:-100000000}"
tsan_messages="${TSAN_MESSAGES:-10000000}"
out="docs/results"
mkdir -p "$out"

plant_bin="$release/apps/rcs_plant/rcs_plant"
rtt_bin="$release/bench/fieldbus/rcs_fieldbus_rtt"
faults_bin="$release/bench/fieldbus/rcs_fieldbus_faults"
stress_bin="$release/bench/fieldbus/rcs_fieldbus_stress"
tsan_stress_bin="$tsan/bench/fieldbus/rcs_fieldbus_stress"

# RCS_COMMIT: for git worktrees, whose .git file points at a host path the container cannot see.
commit="${RCS_COMMIT:-$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)}"
{
  echo "M3 fieldbus results. NOT a real-time measurement: WSL2 kernel (no PREEMPT_RT), Docker,"
  echo "shared with other workloads. Numbers show the protocol's behaviour, not RT guarantees."
  echo
  echo "uname -a: $(uname -a)"
  echo "PREEMPT_RT kernel: $( [ -e /sys/kernel/realtime ] && cat /sys/kernel/realtime || echo 'no (/sys/kernel/realtime absent)')"
  echo "nproc: $(nproc)"
  lscpu | grep -E 'Model name|Thread\(s\) per core|Hypervisor vendor' | sed 's/  */ /g'
  echo "sched_rt_runtime_us: $(cat /proc/sys/kernel/sched_rt_runtime_us)"
  echo "RLIMIT_RTPRIO: $(ulimit -r)  RLIMIT_MEMLOCK: $(ulimit -l)"
  echo "load average at start: $(cat /proc/loadavg)"
  echo "commit: $commit"
  echo "server cpu ${server_cpu}, plant cpu ${plant_cpu}, SCHED_FIFO priority ${priority}, ${boxes} boxes"
  echo "rtt duration ${duration} s, fault trials ${trials}, stress ${stress_messages} messages (release, processes), ${tsan_messages} (tsan, threads)"
} > "$out/m3_environment.txt"
cat "$out/m3_environment.txt"

status=0

# 1. Round trip: rcs_plant (MuJoCo UR5e cell) and the server-side bench, two processes.
shm="/rcs_m3_rtt_$$"
echo "=== round trip (${duration} s)"
"$plant_bin" --shm "$shm" --boxes "$boxes" --cpu "$plant_cpu" --priority "$priority" \
  --status-every-s 0 --unlink --stats-out "$out/m3_rtt_plant.json" &
plant_pid=$!
"$rtt_bin" --shm "$shm" --duration-s "$duration" --cpu "$server_cpu" --priority "$priority" \
  --attach-timeout-s 60 --out "$out/m3_rtt.json" || status=1
kill -TERM "$plant_pid"
wait "$plant_pid" || status=1

# 2. SIGKILL the plant / the server.
echo "=== fault tests (${trials} trials each)"
"$faults_bin" --plant-bin "$plant_bin" --trials "$trials" --boxes "$boxes" --priority "$priority" \
  --server-cpu "$server_cpu" --plant-cpu "$plant_cpu" --out "$out/m3_faults.json" || status=1

# 3. Torn reads: one writer process and two reader processes on one mapping (release, with
#    checksums), and the two-thread version under ThreadSanitizer.
echo "=== stress: processes (${stress_messages} messages)"
"$stress_bin" --mode processes --messages "$stress_messages" --readers 2 --timeout-s 1200 \
  --out "$out/m3_stress_processes.json" || status=1
echo "=== stress: threads under TSan (${tsan_messages} messages)"
TSAN_OPTIONS="${TSAN_OPTIONS:-halt_on_error=1}" /bin/bash scripts/tsan_launcher.sh \
  "$tsan_stress_bin" --mode threads --messages "$tsan_messages" --readers 2 --timeout-s 1200 \
  --out "$out/m3_stress_tsan.json" || status=1

python3 bench/fieldbus/summarize_m3.py "$out"
echo "run_m3.sh: exit ${status}"
exit "$status"
