#!/usr/bin/env bash
# Smoke test of the pinned ArduPlane SITL image (docker/sitl). Needs only Docker.
# Builds the image (cached after the first build), starts SITL with the JSON backend, a parameter
# file and a wiped EEPROM, runs packages/firmware-ardupilot/src/sitl-smoke.test.ts (raw SITL
# behaviour) and then link-sitl.test.ts (the FirmwareLink against SITL) inside SITL's network
# namespace, one after the other on the same SITL instance, and stops SITL again. Exit non-zero on
# any failure.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

name="drone-sim-sitl-smoke-$$"

scripts/sitl.sh build

cleanup() {
  local status=$?
  if [ "$status" -ne 0 ]; then
    echo "--- SITL log ($name) ---" >&2
    scripts/sitl.sh logs --name "$name" >&2 2>&1 || true
  fi
  scripts/sitl.sh stop --name "$name" || status=1
  if docker container inspect "$name" > /dev/null 2>&1; then
    echo "sitl-smoke: $name did not stop" >&2
    status=1
  else
    echo "sitl-smoke: SITL stopped and removed"
  fi
  exit "$status"
}
trap cleanup EXIT

scripts/sitl.sh start --name "$name" --params docker/sitl/params/smoke.parm --fdm-address 127.0.0.1
echo "sitl-smoke: SITL started as $name"

DRONE_SIM_NODE_NETWORK="container:$name" DRONE_SIM_NODE_ENV="SITL_SMOKE=1" \
  scripts/node.sh sh -c '
    set -e
    pnpm install --frozen-lockfile
    pnpm exec vitest run packages/firmware-ardupilot/src/sitl-smoke.test.ts
    pnpm exec vitest run packages/firmware-ardupilot/src/link-sitl.test.ts
  '
