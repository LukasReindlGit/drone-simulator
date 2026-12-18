#!/usr/bin/env bash
# Headless closed-loop hover (#6) on the pinned ArduPlane SITL image (docker/sitl). Needs only Docker.
# Bakes the example's aerodynamics (scripts/aero-bake.sh, #15), builds the image (cached after the
# first build), starts SITL with the copter-tailsitter parameter
# file the firmware profile writes (docker/sitl/params/copter-tailsitter.parm) and a wiped EEPROM,
# runs packages/host/src/hover-sitl.test.ts in free-run inside SITL's network namespace (the JSON
# link on 127.0.0.1:9002, MAVLink status on 127.0.0.1:5760), and stops SITL again. Exit non-zero
# on any failure; on failure the SITL console log is printed.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

name="drone-sim-sitl-hover-$$"

# The hover flies with aerodynamics (#15): bake the example first (read back from its baked/ when
# the same inputs were baked before; the first run builds docker/aero).
scripts/aero-bake.sh examples/x-tail-tailsitter

scripts/sitl.sh build

cleanup() {
  local status=$?
  if [ "$status" -ne 0 ]; then
    echo "--- SITL log ($name) ---" >&2
    scripts/sitl.sh logs --name "$name" >&2 2>&1 || true
  fi
  scripts/sitl.sh stop --name "$name" || status=1
  if docker container inspect "$name" > /dev/null 2>&1; then
    echo "sitl-hover: $name did not stop" >&2
    status=1
  else
    echo "sitl-hover: SITL stopped and removed"
  fi
  exit "$status"
}
trap cleanup EXIT

# Free-run: lockstep paces SITL to our replies, and a large --speedup keeps SITL itself from
# sleeping to hold real time.
scripts/sitl.sh start --name "$name" --params docker/sitl/params/copter-tailsitter.parm \
  --fdm-address 127.0.0.1 --speedup 100
echo "sitl-hover: SITL started as $name"

DRONE_SIM_NODE_NETWORK="container:$name" DRONE_SIM_NODE_ENV="SITL_HOVER=1" \
  scripts/node.sh sh -c '
    set -e
    pnpm install --frozen-lockfile
    pnpm typecheck
    pnpm exec vitest run packages/host/src/hover-params.test.ts packages/host/src/hover-sitl.test.ts
  '
