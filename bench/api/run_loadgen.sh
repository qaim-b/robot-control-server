#!/usr/bin/env bash
# M4 acceptance check: request latency under load.
#
# rcs_loadgen (50 DEALER clients by default, open loop) against rcs_api_demo (StubRobot backend in
# --instant mode, so motions are always accepted and we measure the API, not the fake robot) at
# 1k and 10k requests/s, for a GetState-only workload and a mixed command set. Release build.
#
# Run in the dev container from the repository root:
#   scripts/dev.sh "bench/api/run_loadgen.sh"
# Outputs (docs/results/): m4_loadgen_<mix>_<rate>.json, m4_loadgen.csv, m4_loadgen.png,
# m4_loadgen_env.txt.
set -euo pipefail

# Build root of the presets (TEMPORARY api-branch value; main uses /ws/build/robot-control-server).
BUILD_ROOT=${BUILD_ROOT:-/ws/build/rcs-api}
BUILD=${BUILD:-$BUILD_ROOT/release}
OUT=${OUT:-docs/results}
DURATION=${DURATION:-20}
WARMUP=${WARMUP:-2}
CLIENTS=${CLIENTS:-50}
THREADS=${THREADS:-4}
RATES=${RATES:-"1000 10000"}
MIXES=${MIXES:-"getstate mixed"}

cmake --preset release >/dev/null
cmake --build --preset release --target rcs_api_demo rcs_loadgen
mkdir -p "$OUT"

{
  echo "# M4 load benchmark environment"
  echo "date_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)  (host clock is known to be ~9 h behind)"
  echo "uname -a: $(uname -a)"
  echo "nproc: $(nproc)"
  echo "cpu: $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2- | sed 's/^ //')"
  echo "mem: $(free -m | awk '/Mem:/ {print $2 " MiB total"}')"
  echo "compiler: $(g++-13 --version | head -1)  build: Release (-O3)"
  echo "libzmq: $(pkg-config --modversion libzmq)"
  echo "loadavg_before: $(cat /proc/loadavg)"
  echo "server: rcs_api_demo --instant (StubRobot), PUB at 250 Hz throughout"
  echo "client: rcs_loadgen --clients $CLIENTS --threads $THREADS --duration $DURATION --warmup $WARMUP"
  echo "note: Docker Desktop / WSL2 VM shared with other build jobs; not an isolated machine."
} > "$OUT/m4_loadgen_env.txt"

server_log=$(mktemp)
"$BUILD/src/api/rcs_api_demo" --router tcp://127.0.0.1:5555 --pub tcp://127.0.0.1:5556 \
  --instant > "$server_log" 2>&1 &
server=$!
trap 'kill $server 2>/dev/null || true' EXIT
sleep 0.5

for rate in $RATES; do
  for mix in $MIXES; do
    "$BUILD/src/api/rcs_loadgen" --endpoint tcp://127.0.0.1:5555 --clients "$CLIENTS" \
      --threads "$THREADS" --rate "$rate" --duration "$DURATION" --warmup "$WARMUP" \
      --mix "$mix" --label "${mix}_${rate}" --json "$OUT/m4_loadgen_${mix}_${rate}.json" \
      | tee -a "$OUT/m4_loadgen_env.txt"
  done
done

kill -TERM $server
wait $server || true
trap - EXIT
echo "loadavg_after: $(cat /proc/loadavg)" >> "$OUT/m4_loadgen_env.txt"
echo "server stats:" >> "$OUT/m4_loadgen_env.txt"
sed 's/^/  /' "$server_log" >> "$OUT/m4_loadgen_env.txt"
rm -f "$server_log"

python3 bench/api/plot_loadgen.py "$OUT"
