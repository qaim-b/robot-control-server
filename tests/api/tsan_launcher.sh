#!/usr/bin/env bash
# COPY of robot-control-server main's scripts/tsan_launcher.sh (written for M0/M2), kept here so
# the api branch is self-contained. Only the default log path differs. At merge, main's tsan
# preset points at scripts/tsan_launcher.sh and this copy can be deleted.
#
# Test launcher for the tsan preset (set as CMAKE_CROSSCOMPILING_EMULATOR, which ctest and
# gtest_discover_tests put in front of every test command).
#
# Why it exists: on a kernel with vm.mmap_rnd_bits=32 (WSL2, recent Ubuntu), the clang 18 TSan
# runtime often finds that ASLR placed a mapping where its shadow memory must go. It then tries
# to re-exec itself with personality(ADDR_NO_RANDOMIZE), which Docker's default seccomp profile
# refuses, and dies before main() with
#   ThreadSanitizer: CHECK failed: tsan_platform_linux.cpp:... personality(...) != -1
# or a silent SIGSEGV. Whether a given start works depends only on where ASLR put things, so this
# launcher starts the process again, up to RCS_TSAN_STARTUP_RETRIES times (default 40).
#
# It retries ONLY that start-up failure. A data race report ("WARNING: ThreadSanitizer"), a test
# failure or any crash after the program printed something is passed through unchanged with its
# exit code, so a real problem is never retried away. Each retried start is logged to
# $RCS_TSAN_RETRY_LOG so the number of retries is on record.
#
# The proper fixes (any one): run the container with a seccomp profile that allows
# personality(ADDR_NO_RANDOMIZE), set vm.mmap_rnd_bits=28 on the host/VM, or use LLVM >= 19,
# whose TSan copes with 32 random bits. CI does the second; this launcher is then a no-op.
set -u

max="${RCS_TSAN_STARTUP_RETRIES:-40}"
log="${RCS_TSAN_RETRY_LOG:-/ws/build/rcs-api/logs/tsan_retries.log}"
out="$(mktemp)"
err="$(mktemp)"
trap 'rm -f "$out" "$err"' EXIT

startup_failure() {  # $1 = exit code
  if grep -qs 'ThreadSanitizer: CHECK failed: tsan_platform_linux.cpp' "$out" "$err"; then
    return 0
  fi
  # SIGSEGV (128+11) before the program wrote a single byte: also the TSan start-up path.
  [[ "$1" -eq 139 && ! -s "$out" && ! -s "$err" ]]
}

for ((attempt = 1; ; ++attempt)); do
  "$@" >"$out" 2>"$err"
  rc=$?
  if [[ "$rc" -ne 0 && "$attempt" -lt "$max" ]] && startup_failure "$rc"; then
    continue
  fi
  break
done

if [[ "$attempt" -gt 1 ]]; then
  mkdir -p "$(dirname "$log")" 2>/dev/null &&
    printf '%s attempts=%d rc=%d %s\n' "$(date -u +%FT%TZ)" "$attempt" "$rc" "$*" >>"$log"
  printf '[tsan_launcher] TSan run-time failed to start %d time(s); attempt %d ran\n' \
    "$((attempt - 1))" "$attempt" >&2
fi
cat "$out"
cat "$err" >&2
exit "$rc"
