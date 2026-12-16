#!/usr/bin/env bash
# M4 backpressure checks, from the Release build:
#  1. A stalled state subscriber must not grow server memory or slow requests. Runs the
#     StalledSubscriber tests (tests/api/test_stalled_subscriber.cpp); one STALLED_SUB line per
#     scenario goes to docs/results/m4_stalled_sub.txt.
#  2. BUSY is immediate and the publish period holds. Runs the Server.BusyIsReturnedImmediately*
#     and Server.StateIsPublishedAtTheConfiguredRate tests (tests/api/test_server.cpp, inproc and
#     tcp) and saves the numbers they print to docs/results/m4_busy_and_rate.txt.
#
#   scripts/dev.sh "bench/api/run_stalled_sub.sh"
set -euo pipefail
OUT=${OUT:-docs/results/m4_stalled_sub.txt}
OUT2=${OUT2:-docs/results/m4_busy_and_rate.txt}
# Build root of the presets (TEMPORARY api-branch value; main uses /ws/build/robot-control-server).
BUILD_ROOT=${BUILD_ROOT:-/ws/build/rcs-api}
BIN=$BUILD_ROOT/release/src/api/rcs_api_server_test
cmake --preset release >/dev/null
cmake --build --preset release --target rcs_api_server_test
mkdir -p "$(dirname "$OUT")" "$(dirname "$OUT2")"
log=$(mktemp)
log2=$(mktemp)
set +e
"$BIN" --gtest_filter='StalledSubscriber.*' > "$log" 2>&1
rc=$?
"$BIN" --gtest_filter='Transports/Server.BusyIsReturnedImmediately*:Transports/Server.StateIsPublishedAtTheConfiguredRate*' \
  > "$log2" 2>&1
rc2=$?
set -e
header() {
  echo "date_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)  (host clock is known to be ~9 h behind)"
  echo "uname -a: $(uname -a)"
  echo "loadavg: $(cat /proc/loadavg)"
}
{
  echo "# M4 stalled-subscriber test (Release build)"
  header
  echo "scenario: server publishes state at rate_hz to one SUB that never reads for stall_s,"
  echo "  while a DEALER client pings every 5 ms. queued_for_stalled_sub = messages that had"
  echo "  queued for the stalled SUB (read back afterwards). hwm=0 rows are the control without"
  echo "  a high-water mark. rss_growth_kb is the whole test process (server + subscriber)."
  echo "gtest_exit_code: $rc"
  echo
  grep -E 'STALLED_SUB|OK \]|FAILED' "$log"
} > "$OUT"
{
  echo "# M4 BUSY round trip and publish rate (Release build, tests/api/test_server.cpp)"
  header
  echo "BusyIsReturnedImmediately: the sink always answers busy; 200 MoveJ calls from one C++"
  echo "  client, each timed from send to reply. StateIsPublished: 1 s of a 250 Hz PUB stream."
  echo "gtest_exit_code: $rc2"
  echo
  grep -E 'RUN +\]|BUSY round trip|published [0-9.]+ msg/s|OK \]|FAILED' "$log2"
} > "$OUT2"
cat "$OUT" "$OUT2"
rm -f "$log" "$log2"
[[ $rc -eq 0 && $rc2 -eq 0 ]]
