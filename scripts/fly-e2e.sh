#!/usr/bin/env bash
# The deliverable of #22 end to end. Needs only Docker. Starts scripts/fly.sh (real ArduPlane SITL
# and the host, on 127.0.0.1), then runs packages/host/src/fly-e2e.test.ts in the Node + Chromium
# image (docker/browser): a headless browser opens the printed URL and flies with key events only
# (arm, take off, more than 5 m away, land, disarm, reset, camera). Exit non-zero on any failure;
# on failure fly.sh's output is printed.
#
#   scripts/fly-e2e.sh [SCREENSHOT]   e.g. docs/img/fly-keyboard.png (relative to the repository);
#                                     the pilot's view goes next to it as *-pilot.png
#   DRONE_SIM_FLY_E2E_PORT            the port fly.sh serves on, default 8766
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

port="${DRONE_SIM_FLY_E2E_PORT:-8766}"
tag='drone-sim-browser:node22-chromium'
docker build --quiet --tag "$tag" docker/browser > /dev/null

mkdir -p .cache
log=".cache/fly-e2e-$$.log"
scripts/fly.sh --port "$port" > "$log" 2>&1 &
fly=$!

cleanup() {
  local status=$?
  trap - EXIT
  kill -TERM "$fly" 2> /dev/null || true
  wait "$fly" 2> /dev/null || true
  if [ "$status" -ne 0 ]; then
    echo "--- scripts/fly.sh output ---" >&2
    cat "$log" >&2
  fi
  rm -f "$log"
  exit "$status"
}
trap cleanup EXIT

# Up to 40 minutes: the first run builds the SITL image.
for _ in $(seq 1 4800); do
  grep -q 'Open http://' "$log" && break
  if ! kill -0 "$fly" 2> /dev/null; then
    echo "fly-e2e: scripts/fly.sh ended before it served the page" >&2
    exit 1
  fi
  sleep 0.5
done
grep -q 'Open http://' "$log" || { echo "fly-e2e: scripts/fly.sh did not start" >&2; exit 1; }
echo "fly-e2e: fly.sh serves http://127.0.0.1:$port/"

env_pairs="DRONE_SIM_FLY_URL=http://127.0.0.1:$port/ DRONE_SIM_CHROMIUM=/usr/bin/chromium"
if [ $# -ge 1 ]; then
  mkdir -p "$(dirname "$1")"
  env_pairs="$env_pairs DRONE_SIM_SCREENSHOT=/work/$1"
fi
# The browser reaches 127.0.0.1 of this machine: host networking (it listens on nothing).
DRONE_SIM_NODE_IMAGE="$tag" DRONE_SIM_NODE_NETWORK=host DRONE_SIM_NODE_ENV="$env_pairs" \
  scripts/node.sh pnpm exec vitest run packages/host/src/fly-e2e.test.ts
