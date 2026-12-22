#!/usr/bin/env bash
# ci-stage.sh DIR [REF] -- stage upstream twice and check that it is repeatable.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
dest="${1:?destination required}"
if [[ -n ${2:-} ]]; then export UPSTREAM_REF="$2"; fi
bash "$root/scripts/apply.sh" "$dest"
git -C "$dest" diff --binary > "$dest/../overlay-first.diff"
bash "$root/scripts/apply.sh" "$dest"
git -C "$dest" diff --binary > "$dest/../overlay-second.diff"
cmp "$dest/../overlay-first.diff" "$dest/../overlay-second.diff"
test -s "$dest/../overlay-first.diff"
git -C "$dest" diff --check
diff -r "$root/d455_ovss_producer" "$dest/tools/d455_ovss_producer"
cmp "$root/docker/Dockerfile" "$dest/Dockerfile"
cmp "$root/docker/.dockerignore" "$dest/.dockerignore"
