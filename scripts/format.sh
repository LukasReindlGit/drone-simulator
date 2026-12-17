#!/usr/bin/env bash
# Format one file with the project's formatter (Biome, in Docker). Used by the edit hook,
# see "format" in .claude/workflow.json. Does nothing for files outside the repo or before
# the first install.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
file="$(realpath -- "$1")"
case "$file" in
  "$root"/*) ;;
  *) exit 0 ;;
esac
[ -x "$root/node_modules/.bin/biome" ] || exit 0
exec "$root/scripts/node.sh" node_modules/.bin/biome format --write --no-errors-on-unmatched "./${file#"$root"/}"
