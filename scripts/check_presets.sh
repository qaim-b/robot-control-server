#!/usr/bin/env bash
# Configure, build and test every preset; write a summary to docs/results/preset_check.md (or to
# $OUT). Tests run with scripts/run_tests.sh: tests without the `timing` label in parallel, then
# the timing tests serially (docs/testing.md).
# Run inside the dev container:
#   scripts/dev.sh "scripts/check_presets.sh"            # all presets
#   scripts/dev.sh "scripts/check_presets.sh dev asan"   # a subset
set -uo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
presets=("$@")
if [ ${#presets[@]} -eq 0 ]; then presets=(dev release asan tsan clang-dev); fi

out=${OUT:-docs/results/preset_check.md}
logdir=/ws/build/robot-control-server/logs
mkdir -p "$logdir" "$(dirname "$out")"
export RCS_TSAN_RETRY_LOG="$logdir/tsan_retries.log"  # written by scripts/tsan_launcher.sh

# The ctest summary line ("NN% tests passed, ...") of step $2 (1 or 2) of scripts/run_tests.sh.
step_summary() {
  awk -v s="step $2/2" 'index($0, "=== ") == 1 { on = index($0, s) > 0; next }
                        on && /tests passed/ { print; exit }' "$1"
}

commit="$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)"
dirty="$(git -c safe.directory='*' status --porcelain 2>/dev/null | grep -qv '^??' && echo ' (+ uncommitted changes)')"
{
  echo "# Preset check"
  echo
  echo "- commit: ${commit}${dirty}"
  echo "- kernel: \`$(uname -a)\`"
  echo "- vm.mmap_rnd_bits: $(cat /proc/sys/vm/mmap_rnd_bits 2>/dev/null || echo unknown)"
  echo "- compilers: $(g++-13 --version | head -1); $(clang++-18 --version | head -1)"
  echo "- RT kernel: $( [ -e /sys/kernel/realtime ] && cat /sys/kernel/realtime || echo no)"
  echo
  echo "| preset | configure | build (warnings as errors) | tests |"
  echo "|---|---|---|---|"
} > "$out"

status=0
for p in "${presets[@]}"; do
  cfg=FAIL; bld=FAIL; tst="not run"
  if cmake --preset "$p" > "$logdir/$p.configure.log" 2>&1; then
    cfg=ok
    if cmake --build --preset "$p" > "$logdir/$p.build.log" 2>&1; then
      bld=ok
      rm -f "$RCS_TSAN_RETRY_LOG"
      scripts/run_tests.sh "$p" > "$logdir/$p.test.log" 2>&1 || status=1
      par="$(step_summary "$logdir/$p.test.log" 1)"
      ser="$(step_summary "$logdir/$p.test.log" 2)"
      tst="parallel: ${par:-ctest FAILED to run}; timing (-j1): ${ser:-ctest FAILED to run}"
      failed="$(grep -E '^\s+[0-9]+ - .*\((Failed|Not Run|Timeout|SEGFAULT|Subprocess aborted|Exception|Child aborted)\)' "$logdir/$p.test.log" | sed 's/^[[:space:]]*//' | tr '\n' ';' || true)"
      skipped="$(grep -E '^\s+[0-9]+ - .*\(Skipped\)' "$logdir/$p.test.log" | sed -E 's/^\s+[0-9]+ - ([^ ]+).*/\1/' | tr '\n' ' ' || true)"
      if [ -n "$failed" ]; then tst="$tst; failed: $failed"; fi
      if [ -n "$skipped" ]; then tst="$tst; skipped: ${skipped% }"; fi
      if [ -s "$RCS_TSAN_RETRY_LOG" ]; then
        restarts="$(awk '{split($2, a, "="); n += a[2] - 1} END {print n}' "$RCS_TSAN_RETRY_LOG")"
        procs="$(wc -l < "$RCS_TSAN_RETRY_LOG")"
        worst="$(awk '{split($2, a, "="); if (a[2] > m) m = a[2]} END {print m}' "$RCS_TSAN_RETRY_LOG")"
        tst="$tst; TSan start-up failures retried by scripts/tsan_launcher.sh: $restarts restarts over $procs processes (worst: attempt $worst)"
      fi
      if grep -q 'personality(old_personality | ADDR_NO_RANDOMIZE)' "$logdir/$p.test.log"; then
        tst="BLOCKED by environment: TSan runtime could not disable ASLR (personality() denied by seccomp); $tst"
      fi
    else
      status=1
    fi
  else
    status=1
  fi
  echo "| $p | $cfg | $bld | $tst |" >> "$out"
  echo "[$p] configure=$cfg build=$bld tests=$tst"
done

{
  echo
  echo "Tests ran with \`scripts/run_tests.sh\`: tests without the \`timing\` label in parallel, then"
  echo "the \`timing\` tests one at a time (\`-j1\`); see docs/testing.md."
  echo
  echo "Skipped tests: \`AllocGuardDeathTest.*\` in release (the allocation guard is compiled out);"
  echo "\`RtThread.NoPageFaultsAfterWarmup\` in tsan (the TSan runtime's own trace buffers fault in;"
  echo "see docs/notes/M1-rt-loop.md)."
  echo
  echo "Logs: \`$logdir/<preset>.{configure,build,test}.log\` (in the build volume)."
} >> "$out"
exit $status
