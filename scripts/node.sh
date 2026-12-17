#!/usr/bin/env bash
# Run a command with the project's pinned Node.js and pnpm, inside Docker. Needs only Docker.
#   scripts/node.sh pnpm install
# The repo is mounted at /work; downloads are cached in the git-ignored .cache/ directory.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image='node:22-slim@sha256:be979e5523c76fa4d5ca4ebd3099078f220aa47ec39c48ad5b5df9314debd6eb'

mkdir -p "$root/.cache"
exec docker run --rm --init \
  --name "drone-sim-node-$$" \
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
