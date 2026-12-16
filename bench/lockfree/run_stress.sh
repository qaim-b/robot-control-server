#!/usr/bin/env bash
# M2 acceptance run: 10^8-operation order/integrity stress of SpscRing and Seqlock.
#   scripts/dev.sh "cmake --preset tsan && cmake --build --preset tsan && bench/lockfree/run_stress.sh"
#   bench/lockfree/run_stress.sh [preset=tsan] [ops=100000000]
# Writes docs/results/lockfree/stress_<preset>.json (the JSON records the sanitizer in "build").
# The tsan build is started through scripts/tsan_launcher.sh, which retries only TSan's own
# start-up failure under Docker's default seccomp profile (see that script).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

preset="${1:-tsan}"
ops="${2:-100000000}"
out="docs/results/lockfree"
bin="/ws/build/robot-control-server/${preset}/bench/lockfree/rcs_stress_lockfree"
mkdir -p "$out"

launcher=()
if [[ "$preset" == "tsan" ]]; then
  launcher=(/bin/bash scripts/tsan_launcher.sh)
fi
export TSAN_OPTIONS="${TSAN_OPTIONS:-halt_on_error=1}"
export ASAN_OPTIONS="${ASAN_OPTIONS:-detect_leaks=1}"
start=$(date +%s)
"${launcher[@]}" "$bin" --ops "$ops" --capacity 1024 --readers 3 --out "$out/stress_${preset}.json"
echo "stress (${preset}, ${ops} ops): exit 0 after $(( $(date +%s) - start )) s"
