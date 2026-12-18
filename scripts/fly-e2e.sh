#!/usr/bin/env bash
# The deliverable of #22 end to end. Needs only Docker. Starts scripts/fly.sh (real ArduPlane SITL
# and the host, on 127.0.0.1), then runs packages/host/src/fly-e2e.test.ts in the Node + Chromium
# image (docker/browser): a headless browser opens the printed URL and flies with key events only
# (arm, take off, more than 5 m away, land, disarm, reset, camera). Exit non-zero on any failure;
# on failure fly.sh's output is printed.
#
#   scripts/fly-e2e.sh [--remote] [SCREENSHOT]   SCREENSHOT e.g. docs/img/fly-keyboard.png (relative
#                                     to the repository); the pilot's view goes next to it as
#                                     *-pilot.png, the side view with the flaps moving (#35) as
#                                     *-flaps.png
#   --remote                          remote mode (#28): fly.sh --remote under the prefix /sim/ with a
#                                     random password in a git-ignored file; the browser logs in
#                                     through the login page first (a wrong password, then the
#                                     right one), a second browser is turned away, and it logs out
#                                     at the end. Default port 8767.
#   DRONE_SIM_FLY_E2E_PORT            the port fly.sh serves on, default 8766
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

remote=''
if [ "${1:-}" = "--remote" ]; then
  remote=1
  shift
fi
port="${DRONE_SIM_FLY_E2E_PORT:-$([ -n "$remote" ] && echo 8767 || echo 8766)}"
tag='drone-sim-browser:node22-chromium'
docker build --quiet --tag "$tag" docker/browser > /dev/null

mkdir -p .cache
log=".cache/fly-e2e-$$.log"
fly_args=(--port "$port")
url="http://127.0.0.1:$port/"
password_file=''
if [ -n "$remote" ]; then
  password_file=".cache/fly-e2e-password-$$"
  (umask 077 && head -c 24 /dev/urandom | base64 | tr -d '\n' > "$password_file")
  # The browser opens the host directly, so the origin is the host's own address.
  fly_args+=(--remote --password-file "$password_file" --origin "http://127.0.0.1:$port"
    --base-path /sim/ --trusted-proxy-header X-Forwarded-For)
  url="http://127.0.0.1:$port/sim/"
fi
scripts/fly.sh "${fly_args[@]}" > "$log" 2>&1 &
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
  if [ -n "$password_file" ]; then rm -f "$password_file"; fi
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
echo "fly-e2e: fly.sh serves $url"

env_pairs="DRONE_SIM_FLY_URL=$url DRONE_SIM_CHROMIUM=/usr/bin/chromium"
if [ -n "$password_file" ]; then
  env_pairs="$env_pairs DRONE_SIM_FLY_PASSWORD_FILE=/work/$password_file"
fi
if [ $# -ge 1 ]; then
  mkdir -p "$(dirname "$1")"
  env_pairs="$env_pairs DRONE_SIM_SCREENSHOT=/work/$1"
fi
# The browser reaches 127.0.0.1 of this machine: host networking (it listens on nothing).
DRONE_SIM_NODE_IMAGE="$tag" DRONE_SIM_NODE_NETWORK=host DRONE_SIM_NODE_ENV="$env_pairs" \
  scripts/node.sh pnpm exec vitest run packages/host/src/fly-e2e.test.ts
