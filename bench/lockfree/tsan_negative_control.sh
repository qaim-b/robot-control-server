#!/usr/bin/env bash
# Negative control for the TSan stress check: does it catch a broken ring?
# Builds the SPSC stress harness against a copy of spsc_ring.hpp in which every acquire/release
# (P3, P5, C3, C5 and the observers) is weakened to relaxed, runs it under TSan, and expects a
# data-race report on the slot array. Writes docs/results/lockfree/tsan_negative_control.txt.
#   scripts/dev.sh "bash bench/lockfree/tsan_negative_control.sh"
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

work=/ws/build/robot-control-server/negative_control
out=docs/results/lockfree/tsan_negative_control.txt
rm -rf "$work"
mkdir -p "$work/include/rcs/lockfree" "$(dirname "$out")"
sed -e 's/memory_order_release/memory_order_relaxed/g' \
    -e 's/memory_order_acquire/memory_order_relaxed/g' \
    include/rcs/lockfree/spsc_ring.hpp > "$work/include/rcs/lockfree/spsc_ring.hpp"
cat > "$work/main.cpp" <<'CPP'
#include <cstdio>

#include "stress.hpp"

int main() {
  const rcs::stress::Report r = rcs::stress::stress_spsc(1000000, 64);
  std::printf("order/integrity check: %s\n", r.ok ? "passed" : "FAILED");
  return r.ok ? 0 : 1;
}
CPP
# The mutated header comes first on the include path, so it shadows the real one.
clang++-18 -std=c++20 -O1 -g -fsanitize=thread -fno-pie -no-pie \
  -I "$work/include" -I include -I bench/lockfree "$work/main.cpp" -o "$work/broken_spsc" -pthread

TSAN_OPTIONS="halt_on_error=1" bash scripts/tsan_launcher.sh "$work/broken_spsc" \
  > "$work/run.log" 2>&1
rc=$?
{
  echo "# TSan negative control: SPSC ring with all acquire/release weakened to relaxed"
  echo
  echo "kernel: $(uname -a)"
  echo "mutation: sed s/memory_order_(release|acquire)/memory_order_relaxed/ on spsc_ring.hpp"
  echo "exit code: $rc (66 = TSan reported an error, 0 = nothing found)"
  echo "data race reported: $(grep -q 'WARNING: ThreadSanitizer: data race' "$work/run.log" && echo yes || echo no)"
  echo
  echo "First 40 lines of the TSan report:"
  echo
  grep -n -A39 -m1 'WARNING: ThreadSanitizer' "$work/run.log" | sed 's/^[0-9]*[-:]//' || cat "$work/run.log"
  echo
  echo "The image has no llvm-symbolizer, so the frames above are raw addresses. addr2line on the"
  echo "frames of the two racing accesses (non-PIE binary, so the offsets are addresses):"
  echo
  grep -m1 -A9 'WARNING: ThreadSanitizer' "$work/run.log" | grep -oE 'broken_spsc\+0x[0-9a-f]+' |
    sed 's/.*+//' | while read -r addr; do
      where="$(addr2line -f -C -i -e "$work/broken_spsc" "$addr" | head -4 | paste -sd ' ' |
        sed "s|$PWD/||g; s|$work/||g")"
      echo "  $addr  $where"
    done
} > "$out"
sed -n '1,8p' "$out"
tail -6 "$out"
