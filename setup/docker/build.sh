#!/usr/bin/env bash
# Builds the image "cleanbot-sim" (~3 GB).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
docker build -t cleanbot-sim -f "$HERE/Dockerfile" "$HERE/.."
