#!/usr/bin/env bash
# M6 fault-injection outcomes: runs tests/faults (real 1 kHz RT thread) with a JSON report and
# turns the recorded properties (state path, stop time/distance, ...) into a table.
#   scripts/dev.sh "cmake --build --preset release -j4 && bench/safety/run_faults.sh"
#   bench/safety/run_faults.sh [preset=release] [out_dir=docs/results]
# Writes <out>/m6_fault_injection.json (gtest report) and <out>/m6_fault_injection.md.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

preset="${1:-release}"
out="${2:-docs/results}"
bin="/ws/build/robot-control-server/$preset/tests/faults/rcs_fault_test"
mkdir -p "$out"

status=0
"$bin" --gtest_output="json:$out/m6_fault_injection.json" || status=$?
python3 bench/safety/summarize_faults.py "$out/m6_fault_injection.json" --preset "$preset" \
        --commit "$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)" \
        --uname "$(uname -a)" > "$out/m6_fault_injection.md"
cat "$out/m6_fault_injection.md"
exit "$status"
