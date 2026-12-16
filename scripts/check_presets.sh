#!/usr/bin/env bash
# Configure, build and test every preset; write a summary to docs/results/preset_check.md.
# Run inside the dev container:
#   scripts/dev.sh "scripts/check_presets.sh"            # all presets
#   scripts/dev.sh "scripts/check_presets.sh dev asan"   # a subset
set -uo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
presets=("$@")
if [ ${#presets[@]} -eq 0 ]; then presets=(dev release asan tsan clang-dev); fi

out=docs/results/preset_check.md
logdir=/ws/build/robot-control-server/logs
mkdir -p "$logdir" "$(dirname "$out")"

commit="$(git -c safe.directory='*' rev-parse --short HEAD 2>/dev/null || echo unknown)"
dirty="$(git -c safe.directory='*' status --porcelain 2>/dev/null | grep -qv '^??' && echo ' (+ uncommitted changes)')"
{
  echo "# Preset check"
  echo
  echo "- commit: ${commit}${dirty}"
  echo "- kernel: \`$(uname -a)\`"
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
      ctest --preset "$p" > "$logdir/$p.test.log" 2>&1
      tst="$(grep -E 'tests passed' "$logdir/$p.test.log" || echo 'ctest FAILED to run')"
      failed="$(grep -E '^\s+[0-9]+ - .*\((Failed|Not Run|Timeout|SEGFAULT|Subprocess aborted|Exception|Child aborted)\)' "$logdir/$p.test.log" | sed 's/^[[:space:]]*//' | tr '\n' ';' || true)"
      skipped="$(grep -cE '^\s+[0-9]+ - .*\(Skipped\)' "$logdir/$p.test.log" || true)"
      if [ -n "$failed" ]; then tst="$tst; failed: $failed"; fi
      if [ "${skipped:-0}" != "0" ]; then tst="$tst; skipped: $skipped (allocation-guard death tests; guard is compiled out of Release)"; fi
      if grep -q 'personality(old_personality | ADDR_NO_RANDOMIZE)' "$logdir/$p.test.log"; then
        tst="BLOCKED by environment: TSan runtime could not disable ASLR (vm.mmap_rnd_bits=$(cat /proc/sys/vm/mmap_rnd_bits), personality() denied by seccomp); $tst"
      fi
      grep -q '100% tests passed' "$logdir/$p.test.log" || status=1
    else
      status=1
    fi
  else
    status=1
  fi
  echo "| $p | $cfg | $bld | $tst |" >> "$out"
  echo "[$p] configure=$cfg build=$bld tests=$tst"
done

echo >> "$out"
echo "Logs: \`$logdir/<preset>.{configure,build,test}.log\` (in the build volume)." >> "$out"
exit $status
