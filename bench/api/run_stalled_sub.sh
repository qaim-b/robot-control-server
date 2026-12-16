#!/usr/bin/env bash
# M4 backpressure check: a stalled state subscriber must not grow server memory or slow requests.
# Runs the StalledSubscriber tests (tests/api/test_stalled_subscriber.cpp) from the Release build
# and saves their measurements (one STALLED_SUB line per scenario) to
# docs/results/m4_stalled_sub.txt.
#
#   scripts/dev.sh "bench/api/run_stalled_sub.sh"
set -euo pipefail
OUT=${OUT:-docs/results/m4_stalled_sub.txt}
# Build root of the presets (TEMPORARY api-branch value; main uses /ws/build/robot-control-server).
BUILD_ROOT=${BUILD_ROOT:-/ws/build/rcs-api}
cmake --preset release >/dev/null
cmake --build --preset release --target rcs_api_server_test
mkdir -p "$(dirname "$OUT")"
log=$(mktemp)
set +e
"$BUILD_ROOT"/release/src/api/rcs_api_server_test --gtest_filter='StalledSubscriber.*' \
  > "$log" 2>&1
rc=$?
set -e
{
  echo "# M4 stalled-subscriber test (Release build)"
  echo "date_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)  (host clock is known to be ~9 h behind)"
  echo "uname -a: $(uname -a)"
  echo "loadavg: $(cat /proc/loadavg)"
  echo "scenario: server publishes state at rate_hz to one SUB that never reads for stall_s,"
  echo "  while a DEALER client pings every 5 ms. queued_for_stalled_sub = messages that had"
  echo "  queued for the stalled SUB (read back afterwards). hwm=0 rows are the control without"
  echo "  a high-water mark. rss_growth_kb is the whole test process (server + subscriber)."
  echo "gtest_exit_code: $rc"
  echo
  grep -E 'STALLED_SUB|OK \]|FAILED' "$log"
} > "$OUT"
cat "$OUT"
rm -f "$log"
exit $rc
