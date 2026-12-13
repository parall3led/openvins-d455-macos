#!/usr/bin/env bash
# apply.sh — stage the upstream OpenVINS tree with this repo's additions.
#
# Clones zauberflote1/open_vins beside this repo (or reuses an existing
# checkout passed in $1), applies all patches, and drops the D455 OVSS
# producer in under tools/. After running, the upstream tree is ready to
# `docker build -f <this-repo>/docker/Dockerfile .`.

set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
UPSTREAM_URL="https://github.com/zauberflote1/open_vins.git"
UPSTREAM_DIR="${1:-${HERE}/../open_vins}"

if [[ ! -e "${UPSTREAM_DIR}/.git" ]]; then
  echo "==> Cloning ${UPSTREAM_URL} → ${UPSTREAM_DIR}"
  git clone "${UPSTREAM_URL}" "${UPSTREAM_DIR}"
else
  echo "==> Reusing existing checkout at ${UPSTREAM_DIR}"
fi

UPSTREAM_DIR="$(cd "${UPSTREAM_DIR}" && pwd)"
cd "${UPSTREAM_DIR}"

for patch in "${HERE}"/patches/*.patch; do
  base="$(basename "${patch}")"
  if git apply --check "${patch}" 2>/dev/null; then
    echo "==> Applying ${base}"
    git apply "${patch}"
  elif git apply --check -R "${patch}" 2>/dev/null; then
    echo "==> ${base} already applied — skipping"
  else
    echo "!! ${base} does not apply cleanly against this upstream — aborting."
    echo "   (upstream may have drifted; regenerate the patch with"
    echo "   'git format-patch -1' from your working copy.)"
    exit 1
  fi
done

echo "==> Copying d455_ovss_producer → tools/"
dest="${UPSTREAM_DIR}/tools/d455_ovss_producer"
mkdir -p "$dest"
cp "${HERE}/d455_ovss_producer/"{CMakeLists.txt,d455_ovss_producer.cpp} "$dest/"

echo "==> Staging Dockerfile + .dockerignore at upstream root"
cp "${HERE}/docker/Dockerfile"    "${UPSTREAM_DIR}/Dockerfile"
cp "${HERE}/docker/.dockerignore" "${UPSTREAM_DIR}/.dockerignore"

echo
echo "Done. Upstream tree at: ${UPSTREAM_DIR}"
echo "Next: cd \"${UPSTREAM_DIR}\" && docker build -t openvins-d455 ."
