#!/usr/bin/env bash
# M4 acceptance check: fuzz the msgpack decoders with libFuzzer (clang 18, ASan + UBSan).
#
# Run in the dev container from the repository root:
#   scripts/dev.sh "bench/api/run_fuzz.sh"            # 150 s by default (SECS=...)
# Writes the run summary to docs/results/m4_fuzz.txt. The growing corpus and any crash inputs stay
# in the build volume; copy a crash input to tests/api/fuzz/regressions/ once it is fixed.
set -euo pipefail

SECS=${SECS:-150}
OUT=${OUT:-docs/results/m4_fuzz.txt}
# Build root of the presets (TEMPORARY api-branch value; main uses /ws/build/robot-control-server).
BUILD_ROOT=${BUILD_ROOT:-/ws/build/rcs-api}
BUILD=$BUILD_ROOT/fuzz
BIN=$BUILD/src/api/rcs_api_fuzz_decode
CORPUS=$BUILD/corpus
ARTIFACTS=$BUILD/artifacts

cmake --preset fuzz >/dev/null
cmake --build --preset fuzz
# The corpus carries over between runs; crash artifacts do not (a fixed crash belongs in
# tests/api/fuzz/regressions/, not in the next run's summary).
rm -rf "$ARTIFACTS"
mkdir -p "$CORPUS" "$ARTIFACTS"
cp tests/api/fuzz/seeds/* "$CORPUS/"
corpus_before=$(ls "$CORPUS" | wc -l)
mkdir -p "$(dirname "$OUT")"
log=$(mktemp)

cmd=("$BIN" -max_total_time="$SECS" -print_final_stats=1 -dict=tests/api/fuzz/msgpack.dict
     -max_len=4096 -timeout=10 -rss_limit_mb=2048 -artifact_prefix="$ARTIFACTS/" "$CORPUS")
start_s=$(date +%s)
set +e
"${cmd[@]}" > "$log" 2>&1
rc=$?
set -e
end_s=$(date +%s)

{
  echo "# M4 fuzzing run: msgpack decoders (decode_request, decode_reply, decode_state,"
  echo "# plus the full RequestHandler path), tests/api/fuzz/fuzz_decode.cpp"
  echo "date_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)  (host clock is known to be ~9 h behind)"
  echo "uname -a: $(uname -a)"
  echo "compiler: $(clang++-18 --version | head -1)"
  echo "flags: -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=all (preset 'fuzz')"
  echo "command: ${cmd[*]}"
  echo "wall_clock_seconds: $((end_s - start_s))"
  echo "exit_code: $rc  (0 = no crash, leak, timeout or property violation)"
  echo "seed_corpus_files: $(ls tests/api/fuzz/seeds | wc -l)"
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
