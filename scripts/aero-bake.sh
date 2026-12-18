#!/usr/bin/env bash
# The quick aero bake (#14, docs/08-aerodynamics-and-mass.md) in the solver image docker/aero (XFOIL
# and AVL on the pinned Node image). Needs only Docker.
#   scripts/aero-bake.sh                                  # the tests that run the real solvers
#   scripts/aero-bake.sh examples/x-tail-tailsitter       # bake one aircraft into its baked/
#   scripts/aero-bake.sh examples/x-tail-tailsitter docs/img   # ... and write coefficient plots
# The image is built only if it is not there yet; its tag names the solver versions, so a change of
# docker/aero must change the tag too.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

tag='drone-sim-aero:xfoil6.99-avl3.52'
if ! docker image inspect "$tag" > /dev/null 2>&1; then
  docker build --quiet --tag "$tag" docker/aero > /dev/null
fi

if [ $# -eq 0 ]; then
  DRONE_SIM_NODE_IMAGE="$tag" DRONE_SIM_NODE_ENV='DRONE_SIM_AERO=1' scripts/node.sh sh -c '
    set -e
    pnpm install --frozen-lockfile
    # tsc first, because the packages import the build output of each other (a clean checkout has none).
    pnpm exec tsc --build
    pnpm exec vitest run packages/bake/src/quick-solvers.test.ts
  '
else
  plots=()
  if [ $# -ge 2 ]; then plots=(--plots "$2"); fi
  DRONE_SIM_NODE_IMAGE="$tag" scripts/node.sh sh -c '
    set -e
    pnpm install --frozen-lockfile
    pnpm exec tsc --build packages/bake
    node packages/bake/dist/cli.js "$@"
  ' sh "$1" ${plots[@]+"${plots[@]}"}
fi
