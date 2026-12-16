#!/usr/bin/env bash
# The default test run for one configured and built preset, in two steps (docs/testing.md):
#   1. every test WITHOUT the `timing` label, in parallel (the preset's job count);
#   2. the `timing` tests, one at a time (-j1), so they never compete with each other or with
#      step 1 for CPU.
# Both steps always run; the exit code is non-zero if either failed. Extra arguments go to both
# ctest calls (e.g. -R api, --repeat until-fail:3).
#
# Run inside the dev container:
#   scripts/dev.sh "scripts/run_tests.sh dev"
set -uo pipefail

if [ $# -lt 1 ]; then
  echo "usage: scripts/run_tests.sh <test preset> [extra ctest args...]" >&2
  exit 2
fi
preset="$1"
shift
cd "$(dirname "${BASH_SOURCE[0]}")/.."

echo "=== [$preset] step 1/2: tests without the timing label, in parallel"
ctest --preset "$preset" --label-exclude '^timing$' "$@"
parallel=$?

echo "=== [$preset] step 2/2: timing tests, serially (-j1)"
ctest --preset "$preset" --label-regex '^timing$' -j1 "$@"
serial=$?

echo "=== [$preset] parallel step: exit $parallel; timing step: exit $serial"
[ "$parallel" -eq 0 ] && [ "$serial" -eq 0 ]
