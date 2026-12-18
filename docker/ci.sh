#!/usr/bin/env bash
# Build the mbot_sim image and run every package test inside it.
#
#   mbot_sim/docker/ci.sh [image tag]      (default tag: mbot_sim:ci)
#
# The build context is the directory that holds mbot_ros2_ws and mbot_sim
# side by side, as for `docker compose build`. The tests run on a copy of this
# checkout, so the result does not depend on what was built into the image.
# Exits with 0 only when the build works and no test fails. Any CI system
# with a Docker-capable runner can call it (docs/HANDOVER.md has a GitLab job).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(dirname "${here}")"
context="$(dirname "${repo}")"
image="${1:-mbot_sim:ci}"

if [ ! -d "${context}/mbot_ros2_ws" ]; then
  echo "ci.sh: ${context}/mbot_ros2_ws is missing. Clone it next to mbot_sim." >&2
  exit 2
fi

echo "== Building ${image}"
docker build -f "${repo}/docker/Dockerfile" --target sim -t "${image}" "${context}"

echo "== Testing"
docker run --rm -v "${repo}:/src/mbot_sim:ro" "${image}" bash -c '
  set -e
  mkdir -p /tmp/ws/src
  cp -r /src/mbot_sim /tmp/ws/src/
  rm -rf /tmp/ws/src/mbot_sim/build /tmp/ws/src/mbot_sim/install /tmp/ws/src/mbot_sim/log
  cd /tmp/ws
  if ! colcon build --merge-install --event-handlers console_direct- > build.log 2>&1; then
    tail -n 40 build.log
    exit 1
  fi
  colcon test --merge-install --event-handlers console_direct- > test.log 2>&1 || true
  colcon test-result --all --verbose
'
