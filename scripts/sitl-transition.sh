#!/usr/bin/env bash
# Transition on real ArduPilot (#36): the example tailsitter hovers, tips over into plane flight,
# flies straight and level, tips back up and lands, on the pinned ArduPlane SITL image (docker/sitl),
# flown by the firmware's own tailsitter logic with a scripted pilot. Needs only Docker.
# Bakes the example's aerodynamics (scripts/aero-bake.sh), builds the image (cached after the first
# build), starts SITL with the parameter file the firmware profile writes for the baked example
# (docker/sitl/params/copter-tailsitter.parm, checked by hover-params.test.ts first) and a wiped
# EEPROM, runs packages/host/src/transition-sitl.test.ts in free-run inside SITL's network namespace
# (the JSON link on 127.0.0.1:9002, MAVLink status on 127.0.0.1:5760), and stops SITL again. Exit
# non-zero on any failure; on failure the SITL console log is printed.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

name="drone-sim-sitl-transition-$$"
params="docker/sitl/params/copter-tailsitter.parm"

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
    echo "sitl-transition: $name did not stop" >&2
    status=1
  else
    echo "sitl-transition: SITL stopped and removed"
  fi
  exit "$status"
}
trap cleanup EXIT

scripts/sitl.sh start --name "$name" --params "$params" --fdm-address 127.0.0.1 --speedup 100
echo "sitl-transition: SITL started as $name"

DRONE_SIM_NODE_NETWORK="container:$name" DRONE_SIM_NODE_ENV="SITL_TRANSITION=1" \
  scripts/node.sh sh -c '
    set -e
    pnpm install --frozen-lockfile
    pnpm typecheck
    pnpm exec vitest run packages/host/src/hover-params.test.ts packages/host/src/transition-sitl.test.ts
  '
