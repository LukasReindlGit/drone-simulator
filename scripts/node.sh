#!/usr/bin/env bash
# Run a command with the project's pinned Node.js and pnpm, inside Docker. Needs only Docker.
#   scripts/node.sh pnpm install
# The repo is mounted at /work; downloads are cached in the git-ignored .cache/ directory.
# Optional environment:
#   DRONE_SIM_NODE_NETWORK  passed to docker run --network, e.g. container:drone-sim-sitl to share
#                           the SITL container's network namespace (scripts/sitl-smoke.sh)
#   DRONE_SIM_NODE_ENV      space-separated NAME=value pairs passed to docker run --env
#   DRONE_SIM_NODE_IMAGE    another image with Node 22 in place of the pinned one
#                           (scripts/web-e2e.sh: the same Node plus Chromium)
#   DRONE_SIM_NODE_NAME     the container's name, default drone-sim-node-<pid>; must start with
#                           drone-sim- (scripts/fly.sh stops its host by name)
#   DRONE_SIM_NODE_SECRET_FILE  a file mounted read-only at /run/secrets/drone-sim-password
#                           (scripts/fly.sh --remote --password-file)
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image="${DRONE_SIM_NODE_IMAGE:-node:22-slim@sha256:be979e5523c76fa4d5ca4ebd3099078f220aa47ec39c48ad5b5df9314debd6eb}"

name="${DRONE_SIM_NODE_NAME:-drone-sim-node-$$}"
if [[ "$name" != drone-sim-* ]]; then
  echo "node.sh: container name must start with drone-sim-: $name" >&2
  exit 2
fi

extra=()
if [ -n "${DRONE_SIM_NODE_NETWORK:-}" ]; then
  extra+=(--network "$DRONE_SIM_NODE_NETWORK")
fi
for pair in ${DRONE_SIM_NODE_ENV:-}; do
  extra+=(--env "$pair")
done
if [ -n "${DRONE_SIM_NODE_SECRET_FILE:-}" ]; then
  secret="$(realpath -- "$DRONE_SIM_NODE_SECRET_FILE")"
  extra+=(--volume "$secret:/run/secrets/drone-sim-password:ro")
fi

mkdir -p "$root/.cache"
exec docker run --rm --init \
  --name "$name" \
  ${extra[@]+"${extra[@]}"} \
  --cpus 2 \
  --user "$(id -u):$(id -g)" \
  --volume "$root:/work" \
  --workdir /work \
  --env HOME=/tmp \
  --env CI=true \
  --env COREPACK_HOME=/work/.cache/corepack \
  --env COREPACK_ENABLE_DOWNLOAD_PROMPT=0 \
  --env npm_config_store_dir=/work/.cache/pnpm-store \
  "$image" \
  sh -c 'mkdir /tmp/bin && corepack enable --install-directory /tmp/bin && export PATH="/tmp/bin:$PATH" && exec "$@"' sh "$@"
