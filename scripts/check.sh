#!/usr/bin/env bash
# What CI runs: run this before every merge. Exit non-zero on any failure.
# Needs only Docker (see scripts/node.sh). Accepts optional test selectors, passed to Vitest:
#   scripts/check.sh                     # everything
#   scripts/check.sh packages/physics    # lint + typecheck, and only the matching tests
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

exec scripts/node.sh sh -c '
  set -e
  pnpm install --frozen-lockfile
  pnpm lint
  pnpm typecheck
  pnpm test "$@"
' sh "$@"
