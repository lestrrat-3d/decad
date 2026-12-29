#!/usr/bin/env bash
# Runs before any private file exists: copies the public checkout and downloads what the offline run needs.
set -euo pipefail
. "$(dirname "$0")/image.sh"

mkdir "$work" "$mods"
cp -a "$GITHUB_WORKSPACE/." "$work/"
docker pull --quiet "$image"
docker run --rm "${container_env[@]}" -v "$work:/src:ro" -v "$mods:/mods" -w /src "$image" go mod download
