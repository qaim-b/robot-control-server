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
# The stall scenarios run REPEAT times each: timing on a shared VM varies from run to run.
REPEAT=${REPEAT:-5}
# Build root of the presets (TEMPORARY api-branch value; main uses /ws/build/robot-control-server).
BUILD_ROOT=${BUILD_ROOT:-/ws/build/rcs-api}
BIN=$BUILD_ROOT/release/src/api/rcs_api_server_test
cmake --preset release >/dev/null
cmake --build --preset release --target rcs_api_server_test
mkdir -p "$(dirname "$OUT")" "$(dirname "$OUT2")"
log=$(mktemp)
log2=$(mktemp)
set +e
"$BIN" --gtest_filter='StalledSubscriber.*' --gtest_repeat="$REPEAT" > "$log" 2>&1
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
  echo "repeats: $REPEAT (gtest_repeat; one STALLED_SUB line per scenario per repeat)"
  echo "gtest_exit_code: $rc"
  echo
  grep -E 'STALLED_SUB|OK \]|FAILED' "$log"
  echo
  echo "## per scenario over the repeats: min..max"
  grep '^STALLED_SUB' "$log" | awk '
    function upd(name, v) {
      if (!((k, name) in lo) || v + 0 < lo[k, name] + 0) lo[k, name] = v
      if (!((k, name) in hi) || v + 0 > hi[k, name] + 0) hi[k, name] = v
    }
    {
      for (i = 2; i <= NF; i++) { split($i, kv, "="); f[kv[1]] = kv[2] }
      k = "transport=" f["transport"] " hwm=" f["hwm"] " kernel_buf=" f["kernel_buf"]
      if (!(k in n)) order[++m] = k
      n[k]++
      split("published publish_rate ticks_missed queued_for_stalled_sub rss_growth_kb " \
            "ping_p50_ms ping_p99_ms ping_max_ms state_msg_bytes", names, " ")
      for (j in names) upd(names[j], f[names[j]])
    }
    END {
      for (s = 1; s <= m; s++) {
        k = order[s]
        printf "%s runs=%d", k, n[k]
        split("published publish_rate ticks_missed queued_for_stalled_sub rss_growth_kb " \
              "ping_p50_ms ping_p99_ms ping_max_ms state_msg_bytes", names, " ")
        for (j = 1; j <= 9; j++) printf " %s=%s..%s", names[j], lo[k, names[j]], hi[k, names[j]]
        printf "\n"
      }
    }'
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
