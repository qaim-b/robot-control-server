#!/usr/bin/env bash
# clang-format every C++ file in the repo (run inside the dev container: scripts/dev.sh scripts/format.sh).
# With --check, only report files that would change.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mapfile -t files < <(find include src apps tests bench -name '*.hpp' -o -name '*.cpp' | sort)
if [ "${1:-}" = "--check" ]; then
  clang-format --dry-run --Werror "${files[@]}"
else
  clang-format -i "${files[@]}"
fi
