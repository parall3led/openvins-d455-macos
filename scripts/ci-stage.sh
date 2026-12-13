#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
dest="${1:?upstream destination required}"
ref="${2:?upstream ref required}"
git init "$dest"
git -C "$dest" fetch --depth=1 https://github.com/zauberflote1/open_vins.git "$ref"
git -C "$dest" checkout --detach FETCH_HEAD
git -C "$dest" rev-parse HEAD
bash "$root/scripts/apply.sh" "$dest"
git -C "$dest" diff --binary > "$dest/../overlay-first.diff"
bash "$root/scripts/apply.sh" "$dest"
git -C "$dest" diff --binary > "$dest/../overlay-second.diff"
cmp "$dest/../overlay-first.diff" "$dest/../overlay-second.diff"
git -C "$dest" diff --check
for patch in "$root"/patches/*.patch; do
  git -C "$dest" apply --reverse --check "$patch"
done
diff -r "$root/d455_ovss_producer" "$dest/tools/d455_ovss_producer"
cmp "$root/docker/Dockerfile" "$dest/Dockerfile"
cmp "$root/docker/.dockerignore" "$dest/.dockerignore"
