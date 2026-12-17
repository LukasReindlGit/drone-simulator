#!/usr/bin/env bash
# Local mirror of CI: run this before every merge. Exit non-zero on any failure.
# Accepts optional test selectors in "$@". Keep it in sync with CI.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

if [ ! -f package.json ]; then
  echo 'No code yet (concept phase): nothing to check. The scaffold issue replaces this.'
  exit 0
fi
pnpm install --frozen-lockfile
pnpm lint
pnpm typecheck
pnpm test "$@"
