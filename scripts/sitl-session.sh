#!/usr/bin/env bash
# The session host against the pinned ArduPlane SITL image (docker/sitl), with SITL killed
# mid-flight (#9). Needs only Docker. Starts SITL with the copter-tailsitter parameter file and a
# wiped EEPROM, runs packages/host/src/session-sitl.test.ts in free-run inside SITL's network
# namespace, and kills the SITL container (docker kill) as soon as the test asks for it by writing
# a marker file: the test then expects the session to end in failed(sitl_exited). Exit non-zero on
# any failure; on failure the SITL console log is printed if the container still exists.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

name="drone-sim-sitl-session-$$"
# In the repository (mounted at /work in the Node container), git-ignored.
marker=".cache/sitl-session-$$.kill"
mkdir -p .cache
rm -f "$marker"
watcher=''

# The parameter file is written for the example with its aero bake (#36), so the test compiles it
# with the bake: make it (read back from baked/ when nothing changed; the first run builds docker/aero).
scripts/aero-bake.sh examples/x-tail-tailsitter

scripts/sitl.sh build

cleanup() {
  local status=$?
  if [ -n "$watcher" ]; then
    if [ -f "$marker" ]; then
      wait "$watcher" || status=1
    else
      kill "$watcher" 2> /dev/null || true
      wait "$watcher" 2> /dev/null || true
    fi
  fi
  rm -f "$marker"
  if [ "$status" -ne 0 ]; then
    echo "--- SITL log ($name) ---" >&2
    scripts/sitl.sh logs --name "$name" >&2 2>&1 || true
  fi
  scripts/sitl.sh stop --name "$name" || status=1
  if docker container inspect "$name" > /dev/null 2>&1; then
    echo "sitl-session: $name did not stop" >&2
    status=1
  else
    echo "sitl-session: SITL stopped and removed"
  fi
  exit "$status"
}
trap cleanup EXIT

scripts/sitl.sh start --name "$name" --params docker/sitl/params/copter-tailsitter.parm \
  --fdm-address 127.0.0.1 --speedup 100
echo "sitl-session: SITL started as $name"

# Kill SITL when the test asks for it (at most 5 minutes from now), and wait until it is gone.
(
  for _ in $(seq 1 3000); do
    if [ -f "$marker" ]; then
      docker kill "$name" > /dev/null
      echo "sitl-session: killed $name at simulation time $(cat "$marker")"
      for _ in $(seq 1 100); do
        docker container inspect "$name" > /dev/null 2>&1 || exit 0
        sleep 0.1
      done
      echo "sitl-session: $name still exists after the kill" >&2
      exit 1
    fi
    sleep 0.1
  done
) &
watcher=$!

DRONE_SIM_NODE_NETWORK="container:$name" \
  DRONE_SIM_NODE_ENV="SITL_SESSION=1 SITL_KILL_MARKER=/work/$marker" \
  scripts/node.sh sh -c '
    set -e
    pnpm install --frozen-lockfile
    pnpm typecheck
    pnpm exec vitest run packages/host/src/session-sitl.test.ts
  '
