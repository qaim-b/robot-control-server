#!/usr/bin/env bash
# Run a command inside the Linux dev container.
#   scripts/dev.sh "cmake --preset dev && cmake --build --preset dev && ctest --preset dev"
# Sibling repos (arm-motion-control, robot-control-server) are mounted at /ws/<name>,
# and so is this checkout itself (worktrees have other folder names).
# Build trees live in the Docker volume "robotics-build" at /ws/build, never in the repo
# (the repo sits in OneDrive, which would try to sync every object file).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
name="$(basename "$here")"
parent="$(cd "$here/.." && pwd)"
image="${DEV_IMAGE:-robotics-dev:mujoco-4.1.0}"

# Git Bash on Windows: Docker needs Windows paths, and MSYS must not rewrite /ws/... paths.
winpath() { (cd "$1" && (pwd -W 2>/dev/null || pwd)); }
if pwd -W >/dev/null 2>&1; then export MSYS_NO_PATHCONV=1; fi

mounts=()
for repo in arm-motion-control robot-control-server; do
  if [ -d "$parent/$repo" ]; then
    mounts+=(-v "$(winpath "$parent/$repo"):/ws/$repo")
  fi
done
case " ${mounts[*]} " in *":/ws/$name "*) ;; *) mounts+=(-v "$(winpath "$here"):/ws/$name") ;; esac

# docker/seccomp.json = Docker's default seccomp profile plus one call ThreadSanitizer needs
# at start-up: personality(ADDR_NO_RANDOMIZE). Nothing else is loosened.
security=()
if [ -f "$here/docker/seccomp.json" ]; then
  security=(--security-opt "seccomp=$(winpath "$here/docker")/seccomp.json")
fi

tty=()
if [ -t 0 ] && [ -t 1 ]; then tty=(-t); fi

exec docker run --rm -i "${tty[@]}" \
  --cap-add=SYS_NICE --ulimit rtprio=99 --ulimit memlock=-1 "${security[@]}" \
  "${mounts[@]}" -v robotics-build:/ws/build \
  -w "/ws/$name" "$image" bash -lc "$*"
