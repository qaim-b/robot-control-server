#!/usr/bin/env bash
# rcs_bridge acceptance check: fuzz the WebSocket side with libFuzzer (clang 18, ASan + UBSan).
# The target (tests/bridge/fuzz/fuzz_ws.cpp) feeds bytes through the opening handshake, the frame
# decoder, the command parser and the Translator, and checks properties at each step (see the
# file's header).
#
# Run in the dev container from the repository root:
#   scripts/dev.sh "bench/bridge/run_fuzz.sh"         # 120 s by default (SECS=...)
# Writes the run summary to docs/results/bridge/fuzz.txt. The growing corpus and any crash inputs
# stay in the build volume.
set -euo pipefail

SECS=${SECS:-120}
OUT=${OUT:-docs/results/bridge/fuzz.txt}
BUILD_ROOT=${BUILD_ROOT:-/ws/build/robot-control-server}
BUILD=$BUILD_ROOT/fuzz
BIN=$BUILD/src/bridge/rcs_bridge_fuzz_ws
CORPUS=$BUILD/corpus_bridge_ws
ARTIFACTS=$BUILD/artifacts_bridge_ws

cmake --preset fuzz >/dev/null
cmake --build --preset fuzz --target rcs_bridge_fuzz_ws
rm -rf "$ARTIFACTS"
mkdir -p "$CORPUS" "$ARTIFACTS"
cp tests/bridge/fuzz/seeds/* "$CORPUS/"
corpus_before=$(ls "$CORPUS" | wc -l)
mkdir -p "$(dirname "$OUT")"
log=$(mktemp)

cmd=("$BIN" -max_total_time="$SECS" -print_final_stats=1 -dict=tests/bridge/fuzz/ws.dict
     -max_len=4096 -timeout=10 -rss_limit_mb=2048 -artifact_prefix="$ARTIFACTS/" "$CORPUS")
start_s=$(date +%s)
set +e
"${cmd[@]}" > "$log" 2>&1
rc=$?
set -e
end_s=$(date +%s)

{
  echo "# rcs_bridge fuzzing run: handshake, frame decoder, command parser and Translator,"
  echo "# tests/bridge/fuzz/fuzz_ws.cpp"
  echo "date_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "uname -a: $(uname -a)"
  echo "compiler: $(clang++-18 --version | head -1)"
  echo "flags: -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=all (preset 'fuzz')"
  echo "command: ${cmd[*]}"
  echo "wall_clock_seconds: $((end_s - start_s))"
  echo "exit_code: $rc  (0 = no crash, leak, timeout or property violation)"
  echo "seed_corpus_files: $(ls tests/bridge/fuzz/seeds | wc -l)"
  echo "corpus_files_before: $corpus_before  (seeds + corpus kept from earlier runs)"
  echo "corpus_files_after: $(ls "$CORPUS" | wc -l)"
  echo "crash_artifacts: $(ls "$ARTIFACTS" | wc -l) $(ls "$ARTIFACTS" | tr '\n' ' ')"
  echo
  echo "## libFuzzer start-up and final lines"
  grep -E '^INFO:|Done [0-9]+ runs|^stat::|DONE|ERROR|SUMMARY|deadly|crash-' "$log" || true
  echo
  echo "## last progress lines"
  grep -E '^#[0-9]+' "$log" | tail -5
} > "$OUT"
cat "$OUT"
rm -f "$log"
exit $rc
