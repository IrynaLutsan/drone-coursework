#!/usr/bin/env bash
# unit tests with coverage, no simulation needed
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
docker run --rm -v "$PROJECT_DIR:/workspace" -w /workspace/ros2_ws/src/drone_mission \
    drone-coursework:latest python3 -m pytest test -p no:cacheprovider \
    --cov=drone_mission.core --cov-branch --cov-report=term-missing "$@"
rm -f "$PROJECT_DIR/ros2_ws/src/drone_mission/.coverage"
