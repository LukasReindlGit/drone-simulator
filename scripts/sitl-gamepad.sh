#!/usr/bin/env bash
# A mocked gamepad flies the example tailsitter on ArduPlane SITL through the web app in a headless
# Chromium (#11), then the pilot link is lost and ArduPilot's failsafe decides. Needs only Docker.
# Runs packages/host/src/gamepad-sitl.test.ts once per case, each with a fresh SITL (the pinned
# image, docker/sitl, with the copter-tailsitter parameter file), in the Node + Chromium image
# (docker/browser) inside SITL's network namespace. Exit non-zero on any failure.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# The parameter file is written for the example with its aero bake (#36), so the test compiles it
# with the bake: make it (read back from baked/ when nothing changed; the first run builds docker/aero).
scripts/aero-bake.sh examples/x-tail-tailsitter

scripts/sitl.sh build
tag='drone-sim-browser:node22-chromium'
docker build --quiet --tag "$tag" docker/browser > /dev/null

name=""
cleanup() {
  local status=$?
  if [ -n "$name" ]; then
    if [ "$status" -ne 0 ]; then
      echo "--- SITL log ($name) ---" >&2
      scripts/sitl.sh logs --name "$name" >&2 2>&1 || true
    fi
    scripts/sitl.sh stop --name "$name" || status=1
  fi
  exit "$status"
}
trap cleanup EXIT

# Build the web app once, outside SITL's network namespace.
DRONE_SIM_NODE_IMAGE="$tag" scripts/node.sh sh -c '
  set -e
  pnpm install --frozen-lockfile
  # tsc first: the web app bundles @drone-sim/protocol from its build output (clean checkouts have none).
  pnpm exec tsc --build
  pnpm --filter @drone-sim/web build
'

for flight_case in gamepad-hover browser-loiter; do
  name="drone-sim-sitl-gamepad-$$-$flight_case"
  scripts/sitl.sh start --name "$name" --params docker/sitl/params/copter-tailsitter.parm \
    --fdm-address 127.0.0.1 --speedup 100
  echo "sitl-gamepad: SITL started as $name, case $flight_case"
  DRONE_SIM_NODE_IMAGE="$tag" DRONE_SIM_NODE_NETWORK="container:$name" \
    DRONE_SIM_NODE_ENV="SITL_GAMEPAD=1 SITL_GAMEPAD_CASE=$flight_case DRONE_SIM_CHROMIUM=/usr/bin/chromium" \
    scripts/node.sh pnpm exec vitest run packages/host/src/gamepad-sitl.test.ts
  scripts/sitl.sh stop --name "$name"
  name=""
done
