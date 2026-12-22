#!/usr/bin/env bash
# apply.sh -- stage the pinned OpenVINS tree with this repo's additions.
#
#   ./scripts/apply.sh [DIR]     (default: ../open_vins)
#
# Checks out the revision in scripts/upstream.sh, applies the patches, and
# drops the D455 producer in under tools/. Safe to run again: the tree is
# reset to that state unless it holds changes of your own, which it leaves
# alone and reports.
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
source "$HERE/scripts/upstream.sh"
dir="${1:-$HERE/../open_vins}"
ref="${UPSTREAM_REF:-$UPSTREAM_SHA}"

[[ -d $dir/.git ]] || git init -q "$dir"
cd "$dir"

# Undo what an earlier run applied, so that a new pin or patch can go on.
stamp=.git/d455-overlay.patch
if [[ -s $stamp ]]; then
  git apply -R --check "$stamp" 2>/dev/null || { echo "!! $dir: patched files were edited; commit or move your changes first" >&2; exit 1; }
  git apply -R "$stamp"
  rm "$stamp"
fi
if git rev-parse -q --verify HEAD >/dev/null && ! git diff --quiet HEAD --; then
  echo "!! $dir has local changes; commit or move them first" >&2
  exit 1
fi
if [[ $(git rev-parse -q --verify HEAD || true) != "$ref" ]]; then
  echo "==> Fetching $ref"
  git fetch -q --depth=1 "$UPSTREAM_URL" "$ref"
  git checkout -q --detach FETCH_HEAD
fi

for patch in "$HERE"/patches/*.patch; do
  echo "==> Applying $(basename "$patch")"
  git apply "$patch" || { echo "!! it does not apply to $ref" >&2; git checkout -q -- .; exit 1; }
done
git diff --binary > "$stamp"

rm -rf tools/d455_ovss_producer
mkdir -p tools
cp -R "$HERE/d455_ovss_producer" tools/d455_ovss_producer
cp "$HERE/docker/Dockerfile" Dockerfile
cp "$HERE/docker/.dockerignore" .dockerignore
echo "Staged OpenVINS $(git rev-parse --short HEAD) in $dir"
