#!/usr/bin/env bash
# Removes the container image and the build output. The host OS is untouched.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
docker rm -f cleanbot-sim 2>/dev/null || true
read -rp "Also delete build/ install/ log/ in $REPO? [y/N] " a
if [[ "$a" =~ ^[Yy]$ ]]; then   # files were written by the container as root, so delete them from inside it
  docker run --rm -v "$REPO":/ws cleanbot-sim rm -rf /ws/build /ws/install /ws/log 2>/dev/null \
    || sudo rm -rf "$REPO/build" "$REPO/install" "$REPO/log"
fi
docker rmi cleanbot-sim 2>/dev/null || true
docker image prune -f >/dev/null
echo "Removed."
