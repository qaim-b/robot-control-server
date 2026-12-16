#!/usr/bin/env bash
# M7 binary logger: throughput, drops at 1 kHz, drops under stress.
# Run inside the dev container after building the release preset:
#   scripts/dev.sh "cmake --build --preset release -j4 && bench/obs/run_logger.sh"
#   bench/obs/run_logger.sh [duration_s=30] [out_dir=docs/results]
# Writes <out>/m7_logger.json (all scenarios) and <out>/m7_logger.md.
# The log files go to the build volume (ext4 inside the Docker VM), not the repo, and are
# deleted after each scenario.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

duration="${1:-30}"
out="${2:-docs/results}"
bin="${LOGGER_BIN:-/ws/build/robot-control-server/release/bench/obs/rcs_bench_logger}"
dir="${LOGGER_DIR:-/ws/build/robot-control-server/bench_tmp}"
cpu="${LOGGER_CPU:-2}"
work="$(mktemp -d)"
trap 'rm -f "$work"/*.json; rmdir "$work"' EXIT
mkdir -p "$out" "$dir"

run() {  # name, args...
  local name="$1"
  shift
  echo "=== $name"
  "$bin" --dir "$dir" --label "$name" --out "$work/$name.json" "$@"
}

# Disk and CPU pressure for the stress scenarios: 2 disk writers, 1 I/O syncer, 2 CPU hogs.
start_stress() {  # sets stress_pid
  stress-ng --hdd 2 --hdd-bytes 256M --io 1 --cpu 2 --timeout "$1"s --quiet >/dev/null 2>&1 &
  stress_pid=$!
}

run drain_lossless --mode drain --records 500000
run burst_unthrottled --mode burst --records 200000
run rate_1khz_idle --mode rate --rate-hz 1000 --duration-s "$duration" --cpu "$cpu"
start_stress $((duration + 5))
sleep 2
run rate_1khz_disk_cpu_stress --mode rate --rate-hz 1000 --duration-s "$duration" --cpu "$cpu"
wait "$stress_pid" || true
run rate_10khz_idle --mode rate --rate-hz 10000 --duration-s 10 --cpu "$cpu"
start_stress 15
sleep 2
run rate_1khz_ring64_stress --mode rate --rate-hz 1000 --duration-s 10 --cpu "$cpu" --ring 64 \
    --flush-ms 20
wait "$stress_pid" || true

python3 - "$work" "$out/m7_logger.json" <<'EOF'
import json, sys, pathlib
work, out = pathlib.Path(sys.argv[1]), sys.argv[2]
order = ["drain_lossless", "burst_unthrottled", "rate_1khz_idle", "rate_1khz_disk_cpu_stress",
         "rate_10khz_idle", "rate_1khz_ring64_stress"]
docs = [json.loads((work / f"{n}.json").read_text()) for n in order]
pathlib.Path(out).write_text(json.dumps({"scenarios": docs}, indent=2) + "\n")
EOF
python3 bench/obs/summarize_logger.py "$out/m7_logger.json" \
        --commit "$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)" \
        --stress "stress-ng --hdd 2 --hdd-bytes 256M --io 1 --cpu 2 ($(stress-ng --version 2>&1 | head -1))" \
        > "$out/m7_logger.md"
cat "$out/m7_logger.md"
