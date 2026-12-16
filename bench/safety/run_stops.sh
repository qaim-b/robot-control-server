#!/usr/bin/env bash
# M6 stop table: controlled stop (heartbeat loss) and brake (EStop) at 25/50/75/100 % speed.
# Run inside the dev container after building the release preset:
#   scripts/dev.sh "cmake --build --preset release -j4 && bench/safety/run_stops.sh"
#   bench/safety/run_stops.sh [reps=5] [out_dir=docs/results]
# Writes <out>/m6_stop_table.json (every trial) and <out>/m6_stop_table.md (the table).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

reps="${1:-5}"
out="${2:-docs/results}"
bin="${STOP_BIN:-/ws/build/robot-control-server/release/bench/safety/rcs_bench_stop}"
mkdir -p "$out"

"$bin" --reps "$reps" --cpu "${STOP_CPU:-2}" --priority "${STOP_PRIORITY:-80}" \
       --out "$out/m6_stop_table.json"
python3 bench/safety/summarize_stops.py "$out/m6_stop_table.json" \
        --commit "$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)" \
        > "$out/m6_stop_table.md"
cat "$out/m6_stop_table.md"
