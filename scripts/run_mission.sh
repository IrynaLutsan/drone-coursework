#!/usr/bin/env bash
# usage: scripts/run_mission.sh [base|static|dynamic|full] [label] [launch arguments]
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

SCENARIO="${1:-base}"
LABEL="${2:-$SCENARIO}"
shift $(( $# > 2 ? 2 : $# ))
ensure_container
build_ws
mkdir -p "$PROJECT_DIR/results/$LABEL" "$PROJECT_DIR/logs"
rm -f "$PROJECT_DIR/results/$LABEL/summary.json"
docker exec "$CONTAINER" bash -c "source scripts/ros_env.sh && ros2 launch drone_mission \
    mission.launch.py scenario:=$SCENARIO label:=$LABEL output_dir:=results/$LABEL $*" \
    2>&1 | tee "$PROJECT_DIR/logs/mission_$LABEL.log"
grep -q '"success": true' "$PROJECT_DIR/results/$LABEL/summary.json"
