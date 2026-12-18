#!/usr/bin/env bash
# The web app in a headless Chromium while the session flies (#10). Needs only Docker. Builds the
# web app (Vite) and runs packages/host/src/gateway-browser.test.ts in the pinned Node image plus
# Debian's Chromium (docker/browser). Optional: a path for a screenshot of the page, relative to the
# repository, e.g. `scripts/web-e2e.sh docs/img/flight-view.png`.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

tag='drone-sim-browser:node22-chromium'
docker build --quiet --tag "$tag" docker/browser > /dev/null

env_pairs='DRONE_SIM_CHROMIUM=/usr/bin/chromium'
if [ $# -ge 1 ]; then
  mkdir -p "$(dirname "$1")"
  env_pairs="$env_pairs DRONE_SIM_SCREENSHOT=/work/$1 DRONE_SIM_TOUCH_SCREENSHOT=/work/$(dirname "$1") DRONE_SIM_GRAPHICS_SCREENSHOT=/work/$(dirname "$1")"
fi

DRONE_SIM_NODE_IMAGE="$tag" DRONE_SIM_NODE_ENV="$env_pairs" scripts/node.sh sh -c '
  set -e
  pnpm install --frozen-lockfile
  # tsc first: the web app bundles @drone-sim/protocol from its build output (clean checkouts have none).
  pnpm exec tsc --build
  pnpm --filter @drone-sim/web build
  pnpm exec vitest run packages/host/src/gateway-browser.test.ts packages/host/src/touch-browser.test.ts packages/host/src/graphics-browser.test.ts
'
