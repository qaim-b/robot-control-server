#!/usr/bin/env bash
# M4 acceptance check: every preset builds with warnings as errors and passes the whole suite
# (C++ gtest binaries + the Python client test, all registered with ctest). The suite runs with
# scripts/run_tests.sh: tests without the `timing` label in parallel, then the timing tests
# serially (docs/testing.md).
#
# Run in the dev container from the repository root:
#   scripts/dev.sh "bench/api/run_tests.sh"            # PRESETS="dev asan tsan clang-dev release"
# Writes one summary block per preset to docs/results/m4_tests.txt.
set -uo pipefail

OUT=${OUT:-docs/results/m4_tests.txt}
# Build root of the presets (binaryDir in CMakePresets.json).
BUILD_ROOT=${BUILD_ROOT:-/ws/build/robot-control-server}
PRESETS=${PRESETS:-"dev asan tsan clang-dev release"}
TSAN_RETRY_LOG=${RCS_TSAN_RETRY_LOG:-$BUILD_ROOT/logs/tsan_retries.log}
mkdir -p "$(dirname "$OUT")"

{
  echo "# M4 test runs: configure + build (warnings are errors) + ctest, per preset"
  echo "date_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)  (host clock is known to be ~9 h behind)"
  echo "uname -a: $(uname -a)"
  echo "git: ${GIT_REV:-$(git rev-parse --short HEAD 2>/dev/null || echo 'n/a, pass GIT_REV')}"
} > "$OUT"

overall=0
for p in $PRESETS; do
  dir=$BUILD_ROOT/$p
  mkdir -p "$dir"
  echo >> "$OUT"
  echo "## preset: $p" >> "$OUT"
  if ! cmake --preset "$p" > "$dir/m4_configure.log" 2>&1; then
    echo "configure: FAILED (see $dir/m4_configure.log)" >> "$OUT"
    overall=1
    continue
  fi
  cxx=$(grep -m1 '^CMAKE_CXX_COMPILER:' "$dir/CMakeCache.txt" | cut -d= -f2)
  echo "compiler: $("$cxx" --version | head -1)" >> "$OUT"
  echo "build_type: $(grep -m1 '^CMAKE_BUILD_TYPE:' "$dir/CMakeCache.txt" | cut -d= -f2)" \
       " sanitize: $(grep -m1 '^RCS_SANITIZE:' "$dir/CMakeCache.txt" | cut -d= -f2)" >> "$OUT"
  if ! cmake --build --preset "$p" > "$dir/m4_build.log" 2>&1; then
    echo "build: FAILED (see $dir/m4_build.log)" >> "$OUT"
    grep -E 'error|warning:' "$dir/m4_build.log" | head -20 >> "$OUT"
    overall=1
    continue
  fi
  echo "build: OK (-Werror, so zero warnings)" >> "$OUT"
  [[ $p == tsan ]] && rm -f "$TSAN_RETRY_LOG"
  scripts/run_tests.sh "$p" > "$dir/m4_ctest.log" 2>&1
  rc=$?
  [[ $rc -ne 0 ]] && overall=1
  echo "ctest_exit_code: $rc" >> "$OUT"
  grep -E 'tests passed|Total Test time' "$dir/m4_ctest.log" >> "$OUT"
  grep -E '\((Failed|Timeout|SEGFAULT|Subprocess aborted|Child aborted)\)' "$dir/m4_ctest.log" \
    >> "$OUT"
  grep -E 'api_python_client(_timing)? .*(Passed|Failed)' "$dir/m4_ctest.log" \
    | sed -E 's/^ *//; s/ \.{3,} +/ /' >> "$OUT"
  if [[ $p == tsan ]]; then
    echo "tsan_race_reports: $(grep -c 'WARNING: ThreadSanitizer' "$dir/m4_ctest.log")" >> "$OUT"
    launches=0
    restarts=0
    if [[ -f $TSAN_RETRY_LOG ]]; then
      launches=$(wc -l < "$TSAN_RETRY_LOG")
      restarts=$(awk -F'attempts=' '{split($2, a, " "); s += a[1] - 1} END {print s + 0}' \
                 "$TSAN_RETRY_LOG")
    fi
    echo "tsan_startup_retries: $launches launches needed $restarts extra starts" \
         "(ASLR start-up CHECK only; see scripts/tsan_launcher.sh)" >> "$OUT"
  fi
done

cat "$OUT"
exit $overall
