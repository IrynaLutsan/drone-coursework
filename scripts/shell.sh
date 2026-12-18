#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
ensure_container
docker exec -it "$CONTAINER" bash --rcfile scripts/ros_env.sh
