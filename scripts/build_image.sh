#!/usr/bin/env bash
# builds the base image if missing, then the project layer
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

if ! docker image inspect "$BASE_IMAGE" >/dev/null 2>&1; then
    docker build --target mac -t "$BASE_IMAGE" "$PROJECT_DIR/docker/base"
fi
compose build
