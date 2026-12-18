#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
docker run --rm -v "$PROJECT_DIR:/workspace:ro" drone-coursework:latest \
    python3 scripts/check_route.py "$@"
